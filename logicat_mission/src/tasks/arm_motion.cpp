#include "logicat_mission/tasks/arm_motion.hpp"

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

ArmMotion::ArmMotion(rclcpp::Node & node, RobotState & robot, PlanningIO & io)
: node_(node), robot_(robot), io_(io)
{
  drive_ = pose_param(node_, "arm.drive_pose", drive_);
  observe_ = pose_param(node_, "arm.observe_pose", observe_);
  carry_ = pose_param(node_, "arm.carry_pose", carry_);
  bin_look_ = pose_param(node_, "arm.bin_look_pose", bin_look_);
  next_id_ = static_cast<uint32_t>((node.now().nanoseconds() / 1000000) & 0x3fffffff);
}

void ArmMotion::send(ArmGoal g, StatusDone done)
{
  g.id = ++next_id_;
  goal_id_ = g.id;
  done_ = std::move(done);
  io_.send_arm(g);
}

void ArmMotion::to_pose(const std::string & name, Done done, double joint1)
{
  ArmGoal g;
  g.mode = ArmGoal::POSE;
  g.pose_name = name;
  g.joint1 = static_cast<float>(joint1);
  send(g, [done](const ArmStatus & s) {
      const bool ok = s.state == ArmStatus::SUCCEEDED;
      done(ok, ok ? "" : s.state == ArmStatus::CANCELED ? "canceled by control" :
      (s.fault.code + " " + s.fault.detail));
    });
}

void ArmMotion::grip(bool open, Done done)
{
  ArmGoal g;
  g.mode = ArmGoal::GRIP;
  g.grip_open = open;
  send(g, [done](const ArmStatus & s) {
      const bool ok = s.state == ArmStatus::SUCCEEDED;
      done(ok, ok ? "" : s.state == ArmStatus::CANCELED ? "canceled by control" :
      (s.fault.code + " " + s.fault.detail));
    });
}

void ArmMotion::pick(ArmGoal g, StatusDone done)
{
  g.mode = ArmGoal::PICK;
  send(std::move(g), std::move(done));
}

void ArmMotion::place(ArmGoal g, StatusDone done)
{
  g.mode = ArmGoal::PLACE;
  send(std::move(g), std::move(done));
}

void ArmMotion::cancel()
{
  if (goal_id_ == 0) {
    return;
  }
  ArmGoal g;
  g.mode = ArmGoal::STOP;
  g.id = ++next_id_;
  goal_id_ = 0;
  done_ = nullptr;
  io_.send_arm(g);
}

void ArmMotion::on_status(const ArmStatus & s)
{
  if (s.id != goal_id_ || goal_id_ == 0 || s.state == ArmStatus::RUNNING) {
    return;
  }
  auto done = std::move(done_);
  goal_id_ = 0;
  done_ = nullptr;
  if (done) {
    done(s);
  }
}

}  // namespace logicat_mission
