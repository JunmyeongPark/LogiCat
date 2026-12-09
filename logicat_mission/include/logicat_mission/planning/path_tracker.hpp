// path_tracker: follow the path with a driving mode passed to Nav2 FollowPath (controller_id,
// goal_checker_id, progress_checker_id), BackUp for RETREAT, stuck detection, unstick rotation. docs 4.3, 4.7.
// Result: Event TrackResult (Arrived / Nav2Failed / BackupFailed / PathBlocked), TrackStuck while following,
// or Error. PathBlocked: while following in NORMAL mode the rest of the path is re-checked with the footprint
// (/is_path_valid) every recheck_period; `recheck_confirm` invalid answers in a row cancel FollowPath at once
// instead of driving up to the obstacle and waiting for the stuck detection or the progress checker.
#pragma once

#include <functional>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "logicat_mission/planning/action_call.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "nav2_msgs/action/back_up.hpp"
#include "nav2_msgs/action/drive_on_heading.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/spin.hpp"
#include "nav2_msgs/srv/is_path_valid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

// Nav2 plugin ids of one driving mode (FollowPath goal fields). Agreed with nav2.yaml, docs 4.7.
struct DriveModeIds
{
  std::string controller_id;
  std::string goal_checker_id;
  std::string progress_checker_id;
};

// Names and values read from parameters path_tracker.* (config/mission.yaml).
struct PathTrackerConfig
{
  std::string follow_path_action{"/follow_path"};
  std::string backup_action{"/backup"};
  std::string spin_action{"/spin"};
  std::string drive_on_heading_action{"/drive_on_heading"};   // forward room before a turn
  DriveModeIds normal{"FollowPath", "general_goal_checker", "progress_checker"};
  DriveModeIds approach{"Approach", "precise_goal_checker", "approach_progress_checker"};
  // Backing out along the path it came in on (reverse_out): the controller drives the poses in reverse, facing them.
  DriveModeIds reverse{"Reverse", "precise_goal_checker", "approach_progress_checker"};
  double approach_distance{0.30};   // remaining path length driven in APPROACH mode
  double retreat_distance{0.20};
  double retreat_speed{0.05};       // needs behavior_server backup.minimum_speed <= this
  double unstick_angle{0.6};        // rad
  double clear_speed{0.10};         // m/s forward before a turn (behavior_server drive_on_heading.minimum_speed)
  std::string command_topic{"/cmd_vel_nav"};  // controller output
  std::string output_topic{"/cmd_vel"};       // after velocity_smoother and collision_monitor
  bool stamped{true};               // Nav2 enable_stamped_cmd_vel (Lyrical default true)
  double stuck_time{2.0};
  std::string is_path_valid_service{"/is_path_valid"};
  double recheck_period{0.5};       // s, 0 = off
  int recheck_confirm{2};           // invalid answers in a row
  double recheck_lookahead{-1.0};   // m of path ahead to check, -1 = all of it
};

class PathTracker
{
public:
  PathTracker(rclcpp::Node & node, EventSink sink, RobotState & robot);

  // Follow `path`. With `approach`, the last approach_distance is driven in APPROACH mode (objects, bins).
  void start(uint64_t request_id, const nav_msgs::msg::Path & path, double path_length, bool approach);
  // RETREAT: Nav2 BackUp retreat_distance at retreat_speed.
  void start_retreat(uint64_t request_id);
  // Rotate toward the freer side with Nav2 Spin, the other side if that fails; then `done` (K6, P6).
  void unstick(std::function<void()> done);
  // Turn 180 deg with Nav2 Spin (left, then right if that fails): done(ok, why). Before a floor put-down (X1).
  void turn_around(std::function<void(bool, const std::string &)> done);
  // Drive straight by `distance` m (negative: backward) with Nav2 DriveOnHeading / BackUp, then done(ok, why).
  // Makes room to turn before a plan or a put-down (turn_clearance.hpp).
  void drive_straight(double distance, std::function<void(bool, const std::string &)> done);
  // Drive `path` in reverse (the robot keeps facing along each pose's heading, moving backward) with config.reverse.
  void follow_reverse(const nav_msgs::msg::Path & path, std::function<void(bool, const std::string &)> done);
  void cancel();
  uint8_t mode() const {return mode_;}   // MissionState::MODE_*
  const PathTrackerConfig & config() const {return config_;}

private:
  using FollowPath = nav2_msgs::action::FollowPath;
  using BackUp = nav2_msgs::action::BackUp;
  using Spin = nav2_msgs::action::Spin;
  using DriveOnHeading = nav2_msgs::action::DriveOnHeading;

  void follow(const DriveModeIds & ids, uint8_t mode);
  void spin(double angle, bool retry_other_side, std::function<void()> done);
  double freer_side() const;      // +1 left, -1 right
  void on_command(double v, double w);
  void on_output(double v, double w);
  void watch_stuck();
  void recheck_path();
  void report(EventType type, TrackOutcome outcome, uint16_t nav2_error, const std::string & detail);

  rclcpp::Node & node_;
  EventSink sink_;
  RobotState & robot_;
  PathTrackerConfig config_;
  ActionCall<FollowPath> follow_;
  ActionCall<BackUp> backup_;
  ActionCall<Spin> spin_;
  ActionCall<DriveOnHeading> drive_;

  uint64_t request_id_{0};
  bool running_{false};
  bool following_{false};       // FollowPath running (stuck detection on)
  bool use_approach_{false};
  uint8_t mode_{MissionState::MODE_NONE};
  nav_msgs::msg::Path path_;

  rclcpp::Time last_command_moving_;
  rclcpp::Time last_output_moving_;
  rclcpp::Time stuck_since_;
  bool stuck_reported_{false};
  rclcpp::SubscriptionBase::SharedPtr command_sub_;
  rclcpp::SubscriptionBase::SharedPtr output_sub_;
  rclcpp::TimerBase::SharedPtr stuck_timer_;
  rclcpp::Client<nav2_msgs::srv::IsPathValid>::SharedPtr valid_client_;
  rclcpp::TimerBase::SharedPtr recheck_timer_;
  bool recheck_pending_{false};
  int invalid_in_row_{0};
};

}  // namespace logicat_mission
