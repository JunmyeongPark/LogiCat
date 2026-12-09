// planning_io: everything a planning module may ask of the outside world. planning_master implements it and owns
// every subscription, publisher, action client and timer (plan 0-3, 2: master rule). Modules never create ROS
// entities; results reach them from the master tick, never from a ROS callback (callbacks only store data).
#pragma once

#include <cstdint>
#include <functional>
#include <string>

#include "logicat_interfaces/action/detect.hpp"
#include "logicat_interfaces/msg/arm_goal.hpp"
#include "logicat_interfaces/msg/track_goal.hpp"
#include "logicat_mission/planning/action_call.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

class PlanningIO
{
public:
  using Detect = logicat_interfaces::action::Detect;
  using DetectDone = std::function<void(const ActionCall<Detect>::Result &)>;
  using ErrorFn = std::function<void(const std::string &)>;

  virtual ~PlanningIO() = default;

  virtual rclcpp::Time now() const = 0;
  // Run `fn` in a master tick once `seconds` have passed. Returns a token for cancel_after (0 is never a token).
  virtual uint64_t after(double seconds, std::function<void()> fn) = 0;
  virtual void cancel_after(uint64_t token) = 0;

  // Base motion and arm actions for control (plan 7). Statuses come back through planning_master to the module.
  virtual void send_track(const logicat_interfaces::msg::TrackGoal & g) = 0;
  virtual void send_arm(const logicat_interfaces::msg::ArmGoal & g) = 0;

  // One /detect request at a time (D3: request type). A new request replaces the running one. Returns a token.
  virtual uint64_t detect(const Detect::Goal & g, DetectDone done, ErrorFn error) = 0;
  // Cancel the request with this token if it is still the running one.
  virtual void cancel_detect(uint64_t token) = 0;
};

}  // namespace logicat_mission
