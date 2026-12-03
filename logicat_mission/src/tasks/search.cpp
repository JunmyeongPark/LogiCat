#include "logicat_mission/tasks/search.hpp"

namespace logicat_mission
{

Search::Search(rclcpp::Node & node, EventSink sink)
: node_(node), sink_(std::move(sink))
{
}

void Search::start(uint64_t request_id, bool)
{
  request_id_ = request_id;  // TODO
}

void Search::cancel() {}  // TODO

}  // namespace logicat_mission
