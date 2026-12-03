#include "logicat_mission/tasks/place.hpp"

namespace logicat_mission
{

Place::Place(rclcpp::Node & node, EventSink sink)
: node_(node), sink_(std::move(sink))
{
}

void Place::start(uint64_t request_id, int32_t, int32_t)
{
  request_id_ = request_id;  // TODO
}

void Place::cancel() {}  // TODO

}  // namespace logicat_mission
