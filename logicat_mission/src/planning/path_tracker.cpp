#include "logicat_mission/planning/path_tracker.hpp"

namespace logicat_mission
{

namespace
{
DriveModeIds declare_mode(rclcpp::Node & node, const std::string & mode, const DriveModeIds & def)
{
  const std::string p = "path_tracker." + mode + ".";
  return {
    node.declare_parameter(p + "controller_id", def.controller_id),
    node.declare_parameter(p + "goal_checker_id", def.goal_checker_id),
    node.declare_parameter(p + "progress_checker_id", def.progress_checker_id)};
}
}  // namespace

PathTracker::PathTracker(rclcpp::Node & node, EventSink sink)
: node_(node), sink_(std::move(sink))
{
  auto & c = config_;
  c.follow_path_action = node_.declare_parameter("path_tracker.follow_path_action", c.follow_path_action);
  c.backup_action = node_.declare_parameter("path_tracker.backup_action", c.backup_action);
  c.normal = declare_mode(node_, "normal", c.normal);
  c.approach = declare_mode(node_, "approach", c.approach);
  c.approach_distance = node_.declare_parameter("path_tracker.approach_distance", c.approach_distance);
  c.retreat_distance = node_.declare_parameter("path_tracker.retreat_distance", c.retreat_distance);
  c.retreat_speed = node_.declare_parameter("path_tracker.retreat_speed", c.retreat_speed);
  c.command_topic = node_.declare_parameter("path_tracker.stuck.command_topic", c.command_topic);
  c.output_topic = node_.declare_parameter("path_tracker.stuck.output_topic", c.output_topic);
  c.stuck_time = node_.declare_parameter("path_tracker.stuck.time", c.stuck_time);
}

void PathTracker::start(uint64_t request_id, const Task &, const std::vector<Pose2D> &)
{
  request_id_ = request_id;  // TODO
}

void PathTracker::cancel() {}  // TODO
void PathTracker::unstick() {}  // TODO

}  // namespace logicat_mission
