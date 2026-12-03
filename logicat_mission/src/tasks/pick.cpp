#include "logicat_mission/tasks/pick.hpp"

namespace logicat_mission
{

Pick::Pick(rclcpp::Node & node, EventSink sink)
: node_(node), sink_(std::move(sink))
{
}

void Pick::start(uint64_t request_id, int32_t)
{
  request_id_ = request_id;  // TODO
}

void Pick::cancel() {}  // TODO

}  // namespace logicat_mission
