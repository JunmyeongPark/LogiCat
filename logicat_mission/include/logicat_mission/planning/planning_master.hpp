// planning_master: runs the mission state machine, owns the modules, turns ROS inputs and module results into
// events (docs/state-machine-design.md 1, 9.2). Publishes /mission/state and /mission/events.
#pragma once

#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "logicat_interfaces/msg/mission_event.hpp"
#include "logicat_mission/planning/coverage.hpp"
#include "logicat_mission/planning/path_planner.hpp"
#include "logicat_mission/planning/path_tracker.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/planning/turn_clearance.hpp"
#include "logicat_mission/state/mission_state_machine.hpp"
#include "logicat_mission/tasks/arm_motion.hpp"
#include "logicat_mission/tasks/pick.hpp"
#include "logicat_mission/tasks/place.hpp"
#include "logicat_mission/tasks/search.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace logicat_mission
{

// Time limits per state (docs 9.4), measured from the request (rule 9.2.2-6).
struct Timeouts
{
  double search{60.0};
  double plan{2.0};
  double unstick{25.0};      // two Nav2 Spin tries before planning (K6, P6)
  double track_min{30.0};    // track: max(track_min, track_factor * path length / track_speed)
  double track_factor{3.0};
  double track_speed{0.08};
  double retreat{20.0};
  double pick{45.0};         // still wait + re-observation + executor + carry pose
  double place{40.0};
  double recovery{20.0};
  double turn{20.0};       // X1: turn around before the floor put-down
  double clear_move{20.0};   // straight move for room to turn (turn_clearance.hpp), before a plan or a put-down
};

class PlanningMaster : public rclcpp::Node
{
public:
  explicit PlanningMaster(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void post(const Event & e);   // thread-safe, from module callbacks
  void tick();                  // drain events, check time limits and the gripper, run the state machine
  void apply(const Transition & t);
  void enter(const Transition & t);   // entry actions of 9.2.3
  void start_recovery(uint64_t request_id);
  // PATH_PLANNING entry: no recorded floor object within the turning circle before the plan (turn_clearance.hpp).
  // Drives straight first and then runs `next`, or asks the state machine to put the held object down (X4).
  void make_room_to_turn(uint64_t request_id, std::function<void()> next);
  // The plan was refused at its start (the first turn sweeps a wall or a box where the robot stands): drive straight
  // to where it can turn and plan the same goal again (turn_room_on_map). False: pass the result on as it is.
  bool room_to_turn_on_map(uint64_t request_id);
  // The plan to an object or a bin was refused farther along than its start (z11: a short path bends in a pocket):
  // check a straight approach once instead (turn_clearance.hpp straight_approach). False: pass the result on.
  bool straight_approach_instead(uint64_t request_id);
  // PLACE entry for a put-down behind (X1, X4): back up if the turn needs room, turn around, put it down.
  void put_down_behind(uint64_t request_id);
  void arm_deadline(Module m, double seconds);
  void check_deadline();
  void watch_grip();
  void cancel_all();
  // A behaviour without a transition row of its own (straight move before replanning, goal moved for the turn, ...):
  // logs the text and puts it on /mission/events with from_state == to_state and the reason "act/<key>: <text>",
  // so tools count it by key instead of by the log text (tools/dev/mission_dashboard.py BEHAVIOURS).
  void report_action(const char * key, bool warn, const char * format, ...) __attribute__((format(printf, 4, 5)));
  std::string state_line() const;
  void publish_state(bool force);

  std::unique_ptr<RobotState> robot_;
  std::unique_ptr<TargetPlanner> targets_;
  std::unique_ptr<CoverageMap> coverage_;
  std::unique_ptr<MissionStateMachine> sm_;
  std::unique_ptr<ArmMotion> arm_;
  std::unique_ptr<PathPlanner> planner_;
  std::unique_ptr<PathTracker> tracker_;
  std::unique_ptr<Search> search_;
  std::unique_ptr<Pick> pick_;
  std::unique_ptr<Place> place_;
  Timeouts timeouts_;
  bool turn_clearance_on_{true};
  TurnClearanceParams turn_params_;
  std::optional<Pose2D> clear_failed_at_;   // a straight move failed from here: not tried again from this pose
  double start_collision_{0.30};           // m along the path: a collision this close is the first turn
  std::function<void()> replan_;           // the current PATH_PLANNING request's plan, for room_to_turn_on_map
  uint64_t map_room_request_{0};           // request the moves below were made for
  int map_room_moves_{0};                  // at most two per request
  std::vector<Pose2D> came_in_;            // last path driven (forward headings), to back out along (reverse_out)
  uint64_t straight_request_{0};           // request a straight approach was tried for (once each)
  double straight_max_length_{0.8};        // m, turn_clearance.straight_approach_max (0 = off)
  double grip_lost_time_{0.5};

  std::mutex queue_mutex_;
  std::deque<Event> queue_;
  uint8_t hw_state_{HwState::IDLE};
  bool hw_seen_{false};
  uint8_t fault_in_{MissionState::WAIT};   // state the last FAULT came from (state line "in:")
  rclcpp::Time last_state_pub_;
  uint8_t last_published_state_{255};

  // The one running time limit
  bool deadline_armed_{false};
  rclcpp::Time deadline_;
  Module deadline_module_{Module::None};
  uint64_t deadline_request_{0};

  rclcpp::Time grip_empty_since_;
  bool grip_lost_sent_{false};

  rclcpp::Subscription<HwState>::SharedPtr hw_sub_;
  rclcpp::Publisher<MissionState>::SharedPtr state_pub_;
  rclcpp::Publisher<logicat_interfaces::msg::MissionEvent>::SharedPtr event_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  // Detection while driving (docs/mission-flow.md): Detect at drive_detect_rate in PATH_TRACKING (NORMAL mode),
  // results registered like a scan step in the drive pose.
  void drive_detect();
  std::unique_ptr<ActionCall<logicat_interfaces::action::Detect>> drive_detect_call_;
  rclcpp::TimerBase::SharedPtr drive_detect_timer_;
  bool drive_detect_busy_{false};
};

}  // namespace logicat_mission
