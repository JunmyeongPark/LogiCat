// arm_motion: the planning side's window to control for the arm (plan 6-3, 7). Sends ArmGoal (POSE, PICK, PLACE,
// GRIP, STOP) through PlanningIO and hands the ArmStatus answer to the caller. control moves the arm (named poses,
// IK pick / place, later a VLA policy); planning only says what to do. One action at a time: a new one replaces the
// running one. The pose values (arm.*_pose) are still read here because coverage needs the observation pose geometry
// (drive_polygon); control has its own copy in config/control.yaml and moves the arm with it.
#pragma once

#include <cmath>
#include <functional>
#include <set>
#include <string>
#include <vector>

#include "logicat_interfaces/msg/arm_goal.hpp"
#include "logicat_interfaces/msg/arm_status.hpp"
#include "logicat_mission/planning/planning_io.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

class ArmMotion
{
public:
  using Done = std::function<void(bool ok, const std::string & detail)>;
  using ArmGoal = logicat_interfaces::msg::ArmGoal;
  using ArmStatus = logicat_interfaces::msg::ArmStatus;
  using StatusDone = std::function<void(const ArmStatus &)>;

  ArmMotion(rclcpp::Node & node, RobotState & robot, PlanningIO & io);

  const std::vector<double> & drive_pose() const {return drive_;}
  const std::vector<double> & observe_pose() const {return observe_;}
  const std::vector<double> & carry_pose() const {return carry_;}
  const std::vector<double> & bin_look_pose() const {return bin_look_;}

  // Named pose (drive / observe / carry / bin_look); joint1 replaces the pose's joint1 when not NaN.
  void to_pose(const std::string & name, Done done, double joint1 = std::nan(""));
  // Observation pose with joint1 replaced (search steps, pick re-observation).
  void observe(double joint1, Done done) {to_pose("observe", std::move(done), joint1);}
  // Bin-look pose with joint1 replaced: the camera looks farther ahead to read the bin AprilTags (search).
  void look_for_bins(double joint1, Done done) {to_pose("bin_look", std::move(done), joint1);}
  // Same poses at control's slow speed (arm.slow_speed, POSE "<name>_slow"): the search sweep detects while turning.
  void observe_slow(double joint1, Done done) {to_pose("observe_slow", std::move(done), joint1);}
  void look_for_bins_slow(double joint1, Done done) {to_pose("bin_look_slow", std::move(done), joint1);}
  // Pick / place / floor put-down by control. `done` gets the final ArmStatus (SUCCEEDED, FAILED + fault, CANCELED).
  void pick(ArmGoal g, StatusDone done);
  // ArmGoal GRIP: open (true) or close the gripper only
  void grip(bool open, Done done);
  void place(ArmGoal g, StatusDone done);
  void cancel();

  // From planning_master's tick.
  void on_status(const ArmStatus & s);

private:
  void send(ArmGoal g, StatusDone done);

  rclcpp::Node & node_;
  RobotState & robot_;
  PlanningIO & io_;
  uint32_t next_id_{0};
  uint32_t goal_id_{0};
  StatusDone done_;
  // URDF geometry, the same on every robot (joint offsets are per robot in the driver). See mission.yaml arm.*.
  std::vector<double> drive_{0.0, -0.446, -1.072, 1.985};
  std::vector<double> observe_{0.0, -0.446, -1.072, 1.985};
  std::vector<double> bin_look_{0.0, -1.0, 0.7, 0.3};
  std::vector<double> carry_{0.0, -1.0, 0.7, 0.3};
};

}  // namespace logicat_mission
