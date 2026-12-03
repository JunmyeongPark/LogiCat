// path_tracker: follow the path with a driving mode passed to Nav2 FollowPath (controller_id,
// goal_checker_id, progress_checker_id), BackUp for RETREAT, stuck detection. docs 4.3.
// Result: Event TrackResult (Arrived / Nav2Failed / BackupFailed) and TrackStuck while following.
#pragma once

#include <vector>

#include "logicat_mission/state/mission_types.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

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

private:
  rclcpp::Node & node_;
  EventSink sink_;
  uint64_t request_id_{0};
};

}  // namespace logicat_mission
