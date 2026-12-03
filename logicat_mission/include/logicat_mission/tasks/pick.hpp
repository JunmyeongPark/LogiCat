// pick: wait still, observe again, grasp check, then the swappable ExecutePick executor. docs 4.5.
// Result: Event PickResult (stage Check/Execute, success, fault, reason).
#pragma once

#include <vector>

#include "logicat_mission/state/mission_types.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

class Pick
{
public:
  Pick(rclcpp::Node & node, EventSink sink);

  // Start a request; the result comes back through the sink with the same request_id. TODO
  void start(uint64_t request_id, int32_t object_id);
  // Cancel the running request; its result is then dropped (rule 9.2.2-2). TODO
  void cancel();

private:
  rclcpp::Node & node_;
  EventSink sink_;
  uint64_t request_id_{0};
};

}  // namespace logicat_mission
