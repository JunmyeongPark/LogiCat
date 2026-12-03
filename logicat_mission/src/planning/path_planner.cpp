#include "logicat_mission/planning/path_planner.hpp"

namespace logicat_mission
{

PathPlanner::PathPlanner(rclcpp::Node & node, EventSink sink)
: node_(node), sink_(std::move(sink))
{
}

void PathPlanner::start(uint64_t request_id, const Task &)
{
  request_id_ = request_id;  // TODO
}

void PathPlanner::cancel() {}  // TODO

}  // namespace logicat_mission
