// path_planner: forward path (Nav2 ComputePathToPose + footprint check on the path). docs 4.2.
// Result: Event PlanResult (path_found, footprint_ok, nav2_error). RETREAT does not plan (path_tracker uses BackUp).
#pragma once

#include <vector>

#include "logicat_mission/state/mission_types.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

class PathPlanner
{
public:
  PathPlanner(rclcpp::Node & node, EventSink sink);

  // Start a request; the result comes back through the sink with the same request_id. TODO
  void start(uint64_t request_id, const Task & task);
  // Cancel the running request; its result is then dropped (rule 9.2.2-2). TODO
  void cancel();
  const std::vector<Pose2D> & path() const {return path_;}

private:
  rclcpp::Node & node_;
  EventSink sink_;
  uint64_t request_id_{0};
  std::vector<Pose2D> path_;
};

}  // namespace logicat_mission
