#include "logicat_mission/planning/path_planner.hpp"

namespace logicat_mission
{

PathPlanner::PathPlanner(rclcpp::Node & node, EventSink sink)
: node_(node), sink_(std::move(sink))
{
  auto & c = config_;
  c.compute_path_action = node_.declare_parameter("path_planner.compute_path_action", c.compute_path_action);
  c.planner_id = node_.declare_parameter("path_planner.planner_id", c.planner_id);
  c.is_path_valid_service = node_.declare_parameter("path_planner.is_path_valid_service", c.is_path_valid_service);
}

void PathPlanner::start(uint64_t request_id, const Task &)
{
  request_id_ = request_id;  // TODO
}

void PathPlanner::cancel() {}  // TODO

}  // namespace logicat_mission
