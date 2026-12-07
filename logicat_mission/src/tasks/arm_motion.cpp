#include "logicat_mission/tasks/arm_motion.hpp"

#include <algorithm>
#include <cmath>

namespace logicat_mission
{

namespace
{
std::vector<double> pose_param(rclcpp::Node & node, const std::string & name, const std::vector<double> & def)
{
  auto v = node.declare_parameter(name, def);
  if (v.size() != def.size()) {
    RCLCPP_WARN(node.get_logger(), "%s needs %zu values, using the default", name.c_str(), def.size());
    v = def;
  }
  return v;
}
}  // namespace

ArmMotion::ArmMotion(rclcpp::Node & node, RobotState & robot)
: node_(node), robot_(robot),
  arm_(node, node.declare_parameter("arm.action", std::string("/arm_controller/follow_joint_trajectory"))),
  gripper_(node, node.declare_parameter("arm.gripper_action", std::string("/gripper_controller/follow_joint_trajectory")))
{
  drive_ = pose_param(node_, "arm.drive_pose", drive_);
  observe_ = pose_param(node_, "arm.observe_pose", observe_);
  carry_ = pose_param(node_, "arm.carry_pose", carry_);
  bin_look_ = pose_param(node_, "arm.bin_look_pose", bin_look_);
  speed_ = node_.declare_parameter("arm.speed", speed_);
  min_duration_ = node_.declare_parameter("arm.min_duration", min_duration_);
  gripper_joint_ = node_.get_parameter("grip.joint").as_string();
}

void ArmMotion::move(const std::vector<double> & joints, Done done)
{
  send(arm_, arm_joints_, joints, std::move(done));
}

void ArmMotion::observe(double joint1, Done done)
{
  auto j = observe_;
  j[0] = joint1;
  move(j, std::move(done));
}

void ArmMotion::look_for_bins(double joint1, Done done)
{
  auto j = bin_look_;
  j[0] = joint1;
  move(j, std::move(done));
}

void ArmMotion::gripper(double position, Done done)
{
  send(gripper_, {gripper_joint_}, {position}, std::move(done));
}

void ArmMotion::cancel()
{
  arm_.cancel();
  gripper_.cancel();
}

void ArmMotion::send(
  ActionCall<Fjt> & call, const std::vector<std::string> & names, const std::vector<double> & target, Done done)
{
  double largest = 0.0;
  for (size_t i = 0; i < names.size(); ++i) {
    const auto now = robot_.joint(names[i]);
    largest = std::max(largest, now ? std::fabs(target[i] - *now) : M_PI / 2);
  }
  const double duration = std::max(min_duration_, largest / speed_);

  Fjt::Goal goal;
  goal.trajectory.joint_names = names;
  trajectory_msgs::msg::JointTrajectoryPoint p;
  p.positions = target;
  p.velocities.assign(target.size(), 0.0);
  p.time_from_start = rclcpp::Duration::from_seconds(duration);
  goal.trajectory.points.push_back(p);

  call.send(
    goal,
    [done](const ActionCall<Fjt>::Result & r) {
      const bool ok = r.code == rclcpp_action::ResultCode::SUCCEEDED && r.result &&
      r.result->error_code == Fjt::Result::SUCCESSFUL;
      done(ok, ok ? "" : "trajectory failed: " + (r.result ? r.result->error_string : std::string("no result")));
    },
    [done](const std::string & why) {done(false, why);});
}

}  // namespace logicat_mission
