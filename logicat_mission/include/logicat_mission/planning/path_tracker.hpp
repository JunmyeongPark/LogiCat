// path_tracker: the planning side's window to control for base motion (plan 5-3, 7). It sends TrackGoal (NORMAL with
// an APPROACH part, REVERSE, STRAIGHT, SPIN, STOP) through PlanningIO and turns the TrackStatus answers into events.
// control only executes; path_tracker keeps the planning decisions:
//   - re-check of the rest of the path while driving (K14 -> PathBlocked): NORMAL mode on the drive grid, APPROACH
//     mode with the body rectangle, up to the straight approach at the end
//   - stuck: control commands motion (TrackStatus.commanding) but /cmd_vel after collision_monitor stays zero
//   - unstick toward the freer side (K6, P6), turn around before a put-down (X1), room to turn (turn_clearance)
// Result: Event TrackResult (Arrived / Nav2Failed / BackupFailed / PathBlocked), TrackStuck, or Error.
// All inputs (on_status, on_cmd_vel, tick) come from planning_master's tick; nothing here touches ROS topics.
#pragma once

#include <functional>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "logicat_interfaces/msg/track_goal.hpp"
#include "logicat_interfaces/msg/track_status.hpp"
#include "logicat_mission/planning/obstacle_grid.hpp"
#include "logicat_mission/planning/planning_io.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

struct PathTrackerConfig
{
  double approach_distance{0.30};   // remaining path length driven in APPROACH mode (control switches by itself)
  double retreat_distance{0.20};
  double unstick_angle{0.6};        // rad
  double stuck_time{2.0};           // s commanding while /cmd_vel stays zero
  // Held at a box (2026-12-11 rules: a box blocks the way and is soon taken away): stuck while something only the
  // LiDAR sees (no map wall within a cell) lies within box_hold_margin of the body is not reported for this long
  // more: the collision monitor lets the robot go on once the box is gone. 0 = report at stuck_time as before.
  double box_hold_time{30.0};
  double box_hold_margin{0.08};     // m around the body rectangle
  double recheck_period{0.5};       // s, 0 = off
  int recheck_confirm{2};           // blocked answers in a row
  double recheck_lookahead{-1.0};   // m of path ahead to check, -1 = all of it
  double recheck_skip{0.10};        // m: from this far ahead of the pose nearest the robot
  bool recheck_approach{true};      // re-check in APPROACH mode too (body rectangle, 2026-12-11)
  double response_timeout{0.0};     // s without a TrackStatus for the goal -> Error; 0 = off (no timeouts for now)
  // Backing up (retreat, straight back, back out along the way in) is checked on the grid behind the body first and
  // shortened to the room there (real robot 2026-12-10: the LiDAR barely sees behind, three backward moves hit a
  // wall). reverse_margin < 0: no check (the earlier behaviour).
  double reverse_margin{0.05};             // m kept behind the body
  double reverse_side_margin{0.02};        // m beside the rear strip
  double reverse_footprint_back{0.21};     // m wheel axle -> back of the body (nav2 footprint, coverage.footprint_back)
  double reverse_footprint_half_width{0.158};
};

class PathTracker
{
public:
  using Done = std::function<void(bool ok, const std::string & why)>;
  using TrackGoal = logicat_interfaces::msg::TrackGoal;
  using TrackStatus = logicat_interfaces::msg::TrackStatus;

  PathTracker(rclcpp::Node & node, EventSink sink, RobotState & robot, const ObstacleGrid & grid, PlanningIO & io);

  // Follow `path`. With `approach`, the last approach_distance is driven in APPROACH mode and ends precisely.
  // `pre_spin` (rad, 0 = none): turn on the spot by this much first (path_planner: the shorter start turn sweeps a
  // wall or a box). `unchecked_tail` (m): the end of the path left out of the re-check (the straight approach that
  // stands right at the target); < 0: approach_distance with `approach` (the earlier behaviour), else 0.
  void start(uint64_t request_id, const nav_msgs::msg::Path & path, double path_length, bool approach,
    double pre_spin = 0.0, double unchecked_tail = -1.0);
  // RETREAT: straight back retreat_distance.
  void start_retreat(uint64_t request_id);
  // Rotate toward the freer side, the other side if that fails; then `done` (K6, P6).
  void unstick(std::function<void()> done);
  // Turn 180 deg (left, then right if that fails): done(ok, why). Before a floor put-down (X1).
  void turn_around(Done done);
  // Drive straight by `distance` m (negative: backward), then done(ok, why) (turn_clearance.hpp).
  void drive_straight(double distance, Done done);
  // Drive `path` in reverse (facing along each pose, moving backward).
  void follow_reverse(const nav_msgs::msg::Path & path, Done done);
  void cancel();
  uint8_t mode() const {return mode_;}   // MissionState::MODE_*
  // Body rectangle about base_link (coverage.footprint_*): the re-check in APPROACH mode checks the body, not the
  // drive padding (it drives close to things there on purpose).
  void set_footprint(double back, double front, double half_width) {fp_back_ = back; fp_front_ = front; fp_half_ = half_width;}
  const PathTrackerConfig & config() const {return config_;}

  // From planning_master's tick.
  void on_status(const TrackStatus & s);
  void on_cmd_vel(double v, double w, const rclcpp::Time & received);
  void tick();

private:
  enum class Kind : uint8_t {None, Follow, Retreat, Motion};
  uint32_t send(TrackGoal g, Kind kind, Done done = nullptr);
  void stop_current();
  void recheck_path();
  void watch_stuck();
  double freer_side() const;      // +1 left, -1 right
  // Room to back straight up from where the robot stands, up to `want` (PathTrackerConfig reverse_*).
  double room_behind(double want) const;
  bool rear_clear_at(const Pose2D & p) const;
  void spin(double angle, bool retry_other_side, std::function<void()> done);
  void finish(bool ok, uint16_t code, const std::string & detail, bool canceled_by_other);
  void report(EventType type, TrackOutcome outcome, uint16_t code, const std::string & detail);

  rclcpp::Node & node_;
  EventSink sink_;
  RobotState & robot_;
  const ObstacleGrid & grid_;
  PlanningIO & io_;
  PathTrackerConfig config_;

  uint32_t next_id_{0};
  uint32_t goal_id_{0};          // TrackGoal currently ours
  std::set<uint32_t> stopped_;   // ids we stopped or replaced: their CANCELED is not an error
  Kind kind_{Kind::None};
  Done done_;
  uint64_t request_id_{0};       // mission request of a Follow / Retreat
  bool running_{false};          // a Follow / Retreat whose result is still to report
  uint8_t mode_{MissionState::MODE_NONE};
  std::vector<Pose2D> path_;
  bool approach_{false};      // the path ends with an APPROACH part
  double unchecked_tail_{0.0};  // m at the end of the path the re-check leaves out (it runs into the target)
  double fp_back_{0.21};
  double fp_front_{0.10};
  double fp_half_{0.158};
  rclcpp::Time sent_at_;
  bool status_seen_{false};

  bool commanding_{false};
  rclcpp::Time last_commanding_;
  rclcpp::Time last_output_moving_;
  rclcpp::Time stuck_since_;
  bool stuck_reported_{false};
  bool box_hold_logged_{false};
  rclcpp::Time last_recheck_;
  int blocked_in_row_{0};
};

}  // namespace logicat_mission
