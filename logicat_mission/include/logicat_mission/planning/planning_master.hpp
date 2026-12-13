// planning_master: runs the mission state machine, owns the modules, turns ROS inputs and module results into
// events (docs/state-machine-design.md 1, 9.2). Publishes /mission/state and /mission/events.
// Master rule (2026-12-09 plan 2): this node owns every subscription, publisher, action client and timer of the
// planning block. Callbacks only store what arrived; the tick hands it to the modules (PlanningIO) and runs them.
#pragma once

#include <deque>
#include <map>
#include <vector>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "logicat_interfaces/msg/arm_status.hpp"
#include "logicat_interfaces/msg/floor_object_array.hpp"
#include "logicat_interfaces/msg/mission_event.hpp"
#include "logicat_interfaces/msg/recycle_bin_array.hpp"
#include "logicat_interfaces/msg/track_status.hpp"
#include "logicat_mission/planning/obstacle_grid.hpp"
#include "logicat_mission/planning/planning_io.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/transform_listener.hpp"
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

// Time limits per state (docs 9.4), measured from the request (rule 9.2.2-6). 0 = no limit: the 2026-12-09 plan
// sets no timeouts for now, so every default is 0 (config/mission.yaml keeps the old values as comments).
struct Timeouts
{
  double search{0.0};
  double plan{0.0};
  double unstick{0.0};
  double track_min{0.0};     // track: max(track_min, track_factor * path length / track_speed), 0 = off
  double track_factor{0.0};
  double track_speed{0.08};
  double retreat{0.0};
  double pick{0.0};
  double place{0.0};
  double recovery{0.0};
  double turn{0.0};
  double clear_move{0.0};
};

class PlanningMaster : public rclcpp::Node, public PlanningIO
{
public:
  explicit PlanningMaster(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // PlanningIO (used by the modules, always from the tick)
  rclcpp::Time now() const override {return get_clock()->now();}
  uint64_t after(double seconds, std::function<void()> fn) override;
  void cancel_after(uint64_t token) override;
  void send_track(const logicat_interfaces::msg::TrackGoal & g) override;
  void send_arm(const logicat_interfaces::msg::ArmGoal & g) override;
  uint64_t detect(const Detect::Goal & g, DetectDone done, ErrorFn error) override;
  void cancel_detect(uint64_t token) override;

private:
  void post(const Event & e);   // thread-safe, from module callbacks
  void tick();                  // inputs to modules, timers, events, state machine
  void take_inputs();           // stored messages -> robot state, grid, coverage, path_tracker, arm_motion
  void update_grid();           // camera layer from the recorded objects, combine and pad
  void defer(std::function<void()> fn);   // from ROS callbacks: run in the next tick
  bool free_at(const Pose2D & p) const;   // footprint on map + LiDAR layers (turn_clearance moves)
  void apply(const Transition & t);
  void enter(const Transition & t);   // entry actions of 9.2.3
  void start_recovery(uint64_t request_id);
  // PATH_PLANNING entry: no recorded floor object within the turning circle before the plan (turn_clearance.hpp).
  // Drives straight first and then runs `next`, or asks the state machine to put the held object down (X4).
  // Issue #29: before the base moves (PATH_PLANNING: room to turn, unstick, then tracking) the arm has to be in its
  // travel pose (carry when holding, else drive); after a failed pick it stays above the object otherwise.
  void arm_to_travel_pose(uint64_t id, std::function<void()> next);
  double arm_travel_tolerance_{0.10};   // rad, any joint farther from the travel pose: move the arm first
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
  // /mission/objects and /mission/bins (team request 2026-12-10): the target planner's lists, sent when they change.
  void publish_lists(bool force);

  ObstacleGrid grid_;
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
  int map_room_moves_{0};
  size_t map_cleared_logged_{0};
  double box_wait_max_{30.0};        // path_planner.box_wait.max_time [s], 0 = off
  double box_wait_period_{1.0};      // path_planner.box_wait.period [s]
  uint64_t box_wait_request_{0};     // planning request waiting for a box to go
  double box_wait_since_{0.0};       // [s, node clock]   // grid.map_cleared_cells() last logged
  double rotate_back_out() const;                  // at most two per request
  std::optional<std::vector<Pose2D>> reverse_to_rotate_free() const;   // came_in_ backward until it can turn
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

  // Inputs stored by the callbacks (master rule), taken over in the tick.
  std::mutex in_mutex_;
  nav_msgs::msg::Odometry::ConstSharedPtr in_odom_;
  rclcpp::Time in_odom_time_;
  sensor_msgs::msg::JointState::ConstSharedPtr in_joints_;
  std::deque<sensor_msgs::msg::LaserScan::ConstSharedPtr> in_scans_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr in_map_;
  std::vector<logicat_interfaces::msg::TrackStatus> in_track_;
  std::vector<logicat_interfaces::msg::ArmStatus> in_arm_;
  std::optional<std::pair<double, double>> in_cmd_vel_;
  rclcpp::Time in_cmd_vel_time_;
  std::deque<std::function<void()>> deferred_;
  // after()
  uint64_t next_timer_token_{0};
  std::map<uint64_t, std::pair<rclcpp::Time, std::function<void()>>> timers_;
  // detect()
  std::unique_ptr<ActionCall<Detect>> detect_call_;
  uint64_t detect_token_{0};
  uint64_t detect_owner_{0};
  uint64_t drive_detect_token_{0};
  double drive_detect_period_{1.0};
  rclcpp::Time last_drive_detect_;
  rclcpp::Time last_publish_;

  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::SubscriptionBase::SharedPtr odom_sub_;
  rclcpp::SubscriptionBase::SharedPtr joint_sub_;
  rclcpp::SubscriptionBase::SharedPtr scan_sub_;
  rclcpp::SubscriptionBase::SharedPtr map_sub_;
  rclcpp::SubscriptionBase::SharedPtr track_status_sub_;
  rclcpp::SubscriptionBase::SharedPtr arm_status_sub_;
  rclcpp::SubscriptionBase::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<logicat_interfaces::msg::TrackGoal>::SharedPtr track_pub_;
  rclcpp::Publisher<logicat_interfaces::msg::ArmGoal>::SharedPtr arm_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr coverage_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Subscription<HwState>::SharedPtr hw_sub_;
  rclcpp::Publisher<MissionState>::SharedPtr state_pub_;
  rclcpp::Publisher<logicat_interfaces::msg::MissionEvent>::SharedPtr event_pub_;
  rclcpp::Publisher<logicat_interfaces::msg::FloorObjectArray>::SharedPtr objects_pub_;
  rclcpp::Publisher<logicat_interfaces::msg::RecycleBinArray>::SharedPtr bins_pub_;
  logicat_interfaces::msg::FloorObjectArray last_objects_;   // as last sent, header stamp zeroed (change check)
  logicat_interfaces::msg::RecycleBinArray last_bins_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  // Detection while driving (docs/mission-flow.md): Detect at drive_detect_rate in PATH_TRACKING (NORMAL mode),
  // results registered like a scan step in the drive pose.
  void drive_detect();
  bool drive_detect_busy_{false};
};

}  // namespace logicat_mission
