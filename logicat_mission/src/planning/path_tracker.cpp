#include "logicat_mission/planning/path_tracker.hpp"

namespace logicat_mission
{

PathTracker::PathTracker(rclcpp::Node & node, EventSink sink)
: node_(node), sink_(std::move(sink))
{
}

void PathTracker::start(uint64_t request_id, const Task &, const std::vector<Pose2D> &)
{
  request_id_ = request_id;  // TODO
}

void PathTracker::cancel() {}  // TODO
void PathTracker::unstick() {}  // TODO

}  // namespace logicat_mission
