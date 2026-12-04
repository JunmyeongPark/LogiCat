// Arm and gripper moves through the joint trajectory controllers (arm_controller, gripper_controller).
// Named poses are parameters (arm.*_pose, joint1..joint4 in rad). Used by search, pick, place and the
// FAULT recovery of planning_master. One move at a time: a new move replaces the running one.
#pragma once

#include <functional>
#include <string>
#include <vector>

#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "logicat_mission/planning/action_call.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

class ArmMotion
{
public:
  using Done = std::function<void(bool ok, const std::string & detail)>;

  ArmMotion(rclcpp::Node & node, RobotState & robot);

  const std::vector<double> & drive_pose() const {return drive_;}
  const std::vector<double> & observe_pose() const {return observe_;}
  const std::vector<double> & carry_pose() const {return carry_;}

  // Move joint1..joint4 to `joints`. The duration follows the largest joint change (arm.speed).
  void move(const std::vector<double> & joints, Done done);
  // Observation pose with joint1 replaced (search steps, pick re-observation).
  void observe(double joint1, Done done);
  void gripper(double position, Done done);
  void cancel();

private:
  using Fjt = control_msgs::action::FollowJointTrajectory;
  void send(ActionCall<Fjt> & call, const std::vector<std::string> & names, const std::vector<double> & target,
    Done done);

  rclcpp::Node & node_;
  RobotState & robot_;
  ActionCall<Fjt> arm_;
  ActionCall<Fjt> gripper_;
  std::vector<std::string> arm_joints_{"joint1", "joint2", "joint3", "joint4"};
  std::string gripper_joint_{"gripper_left_joint"};
  std::vector<double> drive_{0.0, -1.0, 0.7, 0.3};
  std::vector<double> observe_{0.0, -0.446, -1.072, 1.252};
  std::vector<double> carry_{0.0, -1.0, 0.7, 0.3};
  double speed_{0.6};         // rad/s of the joint that moves most
  double min_duration_{1.0};  // s
};

}  // namespace logicat_mission
