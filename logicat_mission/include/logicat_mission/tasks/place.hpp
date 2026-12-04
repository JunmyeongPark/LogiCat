// place: check the object is still held and the bin takes its class, call the ExecutePlace server
// (docs 4.6), then back to the drive pose.
// Result: Event PlaceResult
//   stage Check:   reason ClassMismatch (bin does not take this class)
//   stage Execute: success, or the executor's fault (F30, F31, F22, H codes); not holding at the bin is F22
// or Error (server missing, unknown bin, arm failed).
#pragma once

#include <string>

#include "logicat_interfaces/action/execute_place.hpp"
#include "logicat_mission/planning/action_call.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "logicat_mission/tasks/arm_motion.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

class Place
{
public:
  Place(rclcpp::Node & node, EventSink sink, RobotState & robot, ArmMotion & arm, TargetPlanner & targets);

  void start(uint64_t request_id, int32_t object_id, int32_t bin_index);
  // Put the held object on the floor place.floor_x ahead (bin_class "floor"), X1. Result like start().
  void start_drop(uint64_t request_id, int32_t object_id);
  void cancel();

private:
  using ExecutePlace = logicat_interfaces::action::ExecutePlace;
  void report(CheckStage stage, CheckReason reason, bool success, const FaultCode & fault, const std::string & detail);
  void error(const std::string & detail);

  rclcpp::Node & node_;
  EventSink sink_;
  RobotState & robot_;
  ArmMotion & arm_;
  TargetPlanner & targets_;
  ActionCall<ExecutePlace> exec_;
  double exec_timeout_{0.0};
  double floor_x_{0.16};

  uint64_t request_id_{0};
  bool running_{false};
  int32_t object_id_{-1};
};

}  // namespace logicat_mission
