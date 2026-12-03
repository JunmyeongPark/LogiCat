// path_planner: forward path (Nav2 ComputePathToPose + footprint check on the path). docs 4.2.
// Result: Event PlanResult (path_found, footprint_ok, nav2_error). RETREAT does not plan (path_tracker uses BackUp).
#pragma once

#include <string>
#include <vector>

#include "logicat_mission/state/mission_types.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

// Names read from parameters path_planner.* (config/mission.yaml). Agreed with nav2.yaml, docs 4.7.
struct PathPlannerConfig
{
  std::string compute_path_action{"/compute_path_to_pose"};
  std::string planner_id{"GridBased"};
  std::string is_path_valid_service{"/is_path_valid"};  // footprint check of the whole path
};

class PathPlanner
{
public:
  PathPlanner(rclcpp::Node & node, EventSink sink);

  // Start a request; the result comes back through the sink with the same request_id. TODO
  void start(uint64_t request_id, const Task & task);
  // Cancel the running request; its result is then dropped (rule 9.2.2-2). TODO
  void cancel();
  const std::vector<Pose2D> & path() const {return path_;}
  const PathPlannerConfig & config() const {return config_;}

private:
  rclcpp::Node & node_;
  PathPlannerConfig config_;
  EventSink sink_;
  uint64_t request_id_{0};
  std::vector<Pose2D> path_;
};

}  // namespace logicat_mission
