// pick: wait until the base stands still, look at the object again, check it can be picked (planning decides), then
// ArmGoal PICK to control (IK now, a VLA policy later; plan 6-3), confirm with the gripper, ArmGoal POSE carry.
// Result: Event PickResult
//   stage Check:   reason NotFound / ClassUnknown / NotInReach (the object position is updated for C1),
//                  NoView (no floor plane or TF in the re-observation: the object was not checked, C13)
//   stage Execute: success, or the executor's fault (F20, F21, H01/H02); success with an empty gripper is F21
// or Error (server missing, base never still, arm failed).
#pragma once

#include <map>
#include <string>

#include "logicat_interfaces/action/detect.hpp"
#include "logicat_mission/tasks/floor_geometry.hpp"
#include "logicat_mission/planning/action_call.hpp"
#include "logicat_mission/planning/planning_io.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "logicat_mission/tasks/arm_motion.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

class Pick
{
public:
  Pick(rclcpp::Node & node, EventSink sink, RobotState & robot, ArmMotion & arm, TargetPlanner & targets,
    PlanningIO & io);

  void start(uint64_t request_id, int32_t object_id);
  void cancel();

private:
  using Detect = logicat_interfaces::action::Detect;
  void wait_still();
  void observe();
  void check(const Detect::Result & r);
  void execute(const FloorObject & o, double bx, double by, double byaw);
  void report_check(CheckReason reason, const std::string & detail);
  void report_execute(bool success, const FaultCode & fault);
  void error(const std::string & detail);

  rclcpp::Node & node_;
  EventSink sink_;
  RobotState & robot_;
  ArmMotion & arm_;
  TargetPlanner & targets_;
  PlanningIO & io_;
  uint64_t detect_token_{0};
  uint64_t timer_token_{0};

  double reach_x_min_{0.13};
  double reach_x_max_{0.20};
  double reach_y_{0.05};
  double reach_left_{0.0};   // centre of the +-reach_y window (= target_planner.reach_left, 2026-12-12)
  double match_radius_{0.10};
  double still_time_{0.5};
  double still_timeout_{0.0};   // s, 0 = wait as long as it takes (no timeouts for now)
  double settle_{0.5};
  int frames_{0};
  PlaneLimits plane_limits_;
  double observe_joint1_{0.0};
  double grasp_height_ratio_{0.7};

  uint64_t request_id_{0};
  bool running_{false};
  int32_t object_id_{-1};
  rclcpp::Time wait_started_;
};

}  // namespace logicat_mission
