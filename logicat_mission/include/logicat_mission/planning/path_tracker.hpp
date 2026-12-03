// path_tracker: follow the path with a driving mode passed to Nav2 FollowPath (controller_id,
// goal_checker_id, progress_checker_id), BackUp for RETREAT, stuck detection. docs 4.3.
// Result: Event TrackResult (Arrived / Nav2Failed / BackupFailed) and TrackStuck while following.
#pragma once

#include <string>
#include <vector>

#include "logicat_mission/state/mission_types.hpp"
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
  DriveModeIds normal{"FollowPath", "general_goal_checker", "progress_checker"};
  DriveModeIds approach{"Approach", "precise_goal_checker", "approach_progress_checker"};
  double approach_distance{0.30};   // remaining path length driven in APPROACH mode
  double retreat_distance{0.20};
  double retreat_speed{0.05};       // needs behavior_server backup.minimum_speed <= this
  std::string command_topic{"/cmd_vel_nav"};  // controller output
  std::string output_topic{"/cmd_vel"};       // after velocity_smoother and collision_monitor
  double stuck_time{2.0};
};

class PathTracker
{
public:
  PathTracker(rclcpp::Node & node, EventSink sink);

  // Start a request; the result comes back through the sink with the same request_id. TODO
  void start(uint64_t request_id, const Task & task, const std::vector<Pose2D> & path);
  // Cancel the running request; its result is then dropped (rule 9.2.2-2). TODO
  void cancel();
  // Rotate toward the free side (K6, P6). TODO
  void unstick();
  const PathTrackerConfig & config() const {return config_;}

private:
  rclcpp::Node & node_;
  PathTrackerConfig config_;
  EventSink sink_;
  uint64_t request_id_{0};
};

}  // namespace logicat_mission
