// search: observation pose, joint1 scan, Detect per step, camera pose from the floor plane, map registration.
// docs 4.4. Result: Event SearchResult (fault "" / F10 / F11 / F12).
#pragma once

#include <vector>

#include "logicat_mission/state/mission_types.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

class Search
{
public:
  Search(rclcpp::Node & node, EventSink sink);

  // Start a request; the result comes back through the sink with the same request_id. TODO
  void start(uint64_t request_id, bool detect_bins);
  // Cancel the running request; its result is then dropped (rule 9.2.2-2). TODO
  void cancel();

private:
  rclcpp::Node & node_;
  EventSink sink_;
  uint64_t request_id_{0};
};

}  // namespace logicat_mission
