// Copyright 2022 ROBOTIS CO., LTD.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Author: Darby Lim

#include <sstream>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

#include "turtlebot3_manipulation_hardware/turtlebot3_manipulation_system.hpp"
#include "rclcpp/contexts/default_context.hpp"

namespace robotis
{
namespace turtlebot3_manipulation_hardware
{
auto logger = rclcpp::get_logger("turtlebot3_manipulation");

namespace
{
// Joint values from an optional "a b c d" hardware parameter; empty when it is absent.
std::vector<double> arm_pose_parameter(
  const hardware_interface::HardwareInfo & info, const std::string & name)
{
  std::vector<double> pose;
  const auto it = info.hardware_parameters.find(name);
  if (it != info.hardware_parameters.end()) {
    std::istringstream values(it->second);
    for (double value; values >> value; ) {
      pose.push_back(value);
    }
  }
  return pose;
}
}  // namespace

hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (
    hardware_interface::SystemInterface::on_init(params) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  id_ = stoi(info_.hardware_parameters["opencr_id"]);
  usb_port_ = info_.hardware_parameters["opencr_usb_port"];
  baud_rate_ = stoi(info_.hardware_parameters["opencr_baud_rate"]);
  heartbeat_ = 0;

  joints_acceleration_[0] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[1] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[2] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);
  joints_acceleration_[3] = stoi(info_.hardware_parameters["dxl_joints_profile_acceleration"]);

  joints_velocity_[0] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[1] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[2] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);
  joints_velocity_[3] = stoi(info_.hardware_parameters["dxl_joints_profile_velocity"]);

  gripper_acceleration_ = stoi(info_.hardware_parameters["dxl_gripper_profile_acceleration"]);
  gripper_velocity_ = stoi(info_.hardware_parameters["dxl_gripper_profile_velocity"]);

  // Optional: gripper Goal Current [raw, 1 = 2.69 mA]. Clamped to [0, MAX_GOAL_CURRENT].
  const auto goal_current_param = info_.hardware_parameters.find("dxl_gripper_goal_current");
  if (goal_current_param != info_.hardware_parameters.end()) {
    int requested = 0;
    try {
      requested = std::stoi(goal_current_param->second);
    } catch (const std::exception &) {
      RCLCPP_ERROR(
        logger, "dxl_gripper_goal_current is not an integer: '%s'",
        goal_current_param->second.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    const int clamped = std::clamp<int>(requested, 0, opencr::grippers::MAX_GOAL_CURRENT);
    if (clamped != requested) {
      RCLCPP_WARN(
        logger, "dxl_gripper_goal_current %d clamped to %d (allowed 0..%d)",
        requested, clamped, opencr::grippers::MAX_GOAL_CURRENT);
    }
    gripper_goal_current_ = static_cast<int16_t>(clamped);
  }

  arm_ready_positions_ = arm_pose_parameter(info_, "arm_ready_positions");
  arm_rest_positions_ = arm_pose_parameter(info_, "arm_rest_positions");
  const auto lift_pitch = arm_pose_parameter(info_, "arm_ready_lift_pitch");
  if (!lift_pitch.empty()) {
    arm_ready_lift_pitch_ = lift_pitch[0];
  }
  for (const auto * pose : {&arm_ready_positions_, &arm_rest_positions_}) {
    if (pose->empty()) {
      continue;
    }
    if (pose->size() != 4) {
      RCLCPP_FATAL(logger, "arm_ready_positions and arm_rest_positions need 4 joint values");
      return hardware_interface::CallbackReturn::ERROR;
    }
    for (size_t i = 0; i < 4; ++i) {
      const auto & joint = info_.joints[i + 2];
      const auto & limits = joint.command_interfaces[0];
      if ((*pose)[i] < std::stod(limits.min) || (*pose)[i] > std::stod(limits.max)) {
        RCLCPP_FATAL(
          logger, "Arm pose value %.3f for %s is outside its command limits",
          (*pose)[i], joint.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
  }

  for (auto [name, value] : {std::pair{"heartbeat_period", &heartbeat_period_},
      std::pair{"arm_refresh_period", &arm_refresh_period_}})
  {
    const auto it = info_.hardware_parameters.find(name);
    if (it != info_.hardware_parameters.end()) {
      *value = std::stod(it->second);
    }
  }
  if (heartbeat_period_ <= 0.0 || heartbeat_period_ >= 0.5 || arm_refresh_period_ <= 0.0) {
    RCLCPP_FATAL(logger, "heartbeat_period must be in (0, 0.5) s and arm_refresh_period > 0 s");
    return hardware_interface::CallbackReturn::ERROR;
  }

  const auto reversed = info_.hardware_parameters.find("wheels_reversed");
  wheels_reversed_ = reversed != info_.hardware_parameters.end() && reversed->second == "true";
  if (wheels_reversed_) {
    RCLCPP_WARN(logger, "wheels_reversed: negating wheel commands and encoder feedback");
  }

  opencr_ = std::make_unique<OpenCR>(id_);
  std::array<double, 4> joint_offsets{0.0, 0.0, 0.0, 0.0};
  const auto offsets_param = info_.hardware_parameters.find("joint_position_offsets");
  if (offsets_param != info_.hardware_parameters.end()) {
    std::istringstream stream(offsets_param->second);
    for (auto & offset : joint_offsets) {
      if (!(stream >> offset)) {
        RCLCPP_ERROR(logger, "joint_position_offsets needs 4 numbers: '%s'", offsets_param->second.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
  }
  opencr_->set_joint_offsets(joint_offsets);
  RCLCPP_INFO(
    logger, "Joint offsets [rad]: %.4f %.4f %.4f %.4f",
    joint_offsets[0], joint_offsets[1], joint_offsets[2], joint_offsets[3]);
  if (opencr_->open_port(usb_port_)) {
    RCLCPP_INFO(logger, "Succeeded to open port");
  } else {
    RCLCPP_FATAL(logger, "Failed to open port");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (opencr_->set_baud_rate(baud_rate_)) {
    RCLCPP_INFO(logger, "Succeeded to set baudrate");
  } else {
    RCLCPP_FATAL(logger, "Failed to set baudrate");
    return hardware_interface::CallbackReturn::ERROR;
  }

  int32_t model_number = opencr_->ping();
  RCLCPP_INFO(logger, "OpenCR Model Number %d", model_number);

  if (opencr_->is_connect_manipulator()) {
    RCLCPP_INFO(logger, "Connected manipulator");
  } else {
    RCLCPP_FATAL(logger, "Not connected manipulator");
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (opencr_->is_connect_wheels()) {
    RCLCPP_INFO(logger, "Connected wheels");
  } else {
    RCLCPP_FATAL(logger, "Not connected wheels");
    return hardware_interface::CallbackReturn::ERROR;
  }

  dxl_wheel_commands_.resize(2, 0.0);

  dxl_joint_commands_.resize(4, 0.0);
  dxl_joint_commands_[0] = 0.0;
  dxl_joint_commands_[1] = -1.05;
  dxl_joint_commands_[2] = 1.05;
  dxl_joint_commands_[3] = 0.0;

  dxl_gripper_commands_.resize(2, 0.0);

  dxl_positions_.resize(info_.joints.size(), 0.0);
  dxl_velocities_.resize(info_.joints.size(), 0.0);

  opencr_sensor_states_.resize(
    info_.sensors[0].state_interfaces.size() +
    info_.sensors[1].state_interfaces.size(),
    0.0);

  // Ctrl+C on the launch: fold the arm to the rest pose (on_deactivate) before the process ends.
  const auto fold = info_.hardware_parameters.find("fold_on_shutdown");
  fold_on_shutdown_ = fold == info_.hardware_parameters.end() || fold->second != "false";
  if (fold_on_shutdown_) {
    pre_shutdown_handle_ = rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback(
      [this]() {
        if (active_) {
          RCLCPP_INFO(logger, "Shutting down: folding the arm before torque off");
          on_deactivate(rclcpp_lifecycle::State());
        }
      });
  }

  return hardware_interface::CallbackReturn::SUCCESS;
}

TurtleBot3ManipulationSystemHardware::~TurtleBot3ManipulationSystemHardware()
{
  if (pre_shutdown_handle_) {
    rclcpp::contexts::get_global_default_context()->remove_pre_shutdown_callback(*pre_shutdown_handle_);
  }
}

std::vector<hardware_interface::StateInterface>
TurtleBot3ManipulationSystemHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (uint8_t i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &dxl_positions_[i]));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &dxl_velocities_[i]));
  }

  // Gripper motor Present Current [A] as "effort" of the driven gripper joint (index 6).
  // Unit is ampere, not N or N*m. Not declared in the URDF; exported by this plugin only.
  state_interfaces.emplace_back(
    hardware_interface::StateInterface(
      info_.joints[6].name, hardware_interface::HW_IF_EFFORT, &gripper_current_));

  for (uint8_t i = 0, k = 0; i < info_.sensors.size(); i++) {
    for (uint8_t j = 0; j < info_.sensors[i].state_interfaces.size(); j++) {
      state_interfaces.emplace_back(
        hardware_interface::StateInterface(
          info_.sensors[i].name,
          info_.sensors[i].state_interfaces[j].name,
          &opencr_sensor_states_[k++])
      );
    }
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface>
TurtleBot3ManipulationSystemHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[0].name, hardware_interface::HW_IF_VELOCITY, &dxl_wheel_commands_[0]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[1].name, hardware_interface::HW_IF_VELOCITY, &dxl_wheel_commands_[1]));

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[2].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[0]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[3].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[1]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[4].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[2]));
  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[5].name, hardware_interface::HW_IF_POSITION, &dxl_joint_commands_[3]));

  command_interfaces.emplace_back(
    hardware_interface::CommandInterface(
      info_.joints[6].name, hardware_interface::HW_IF_POSITION, &dxl_gripper_commands_[0]));

  return command_interfaces;
}

hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  std::lock_guard<std::mutex> lock(io_mutex_);
  RCLCPP_INFO(logger, "Ready for start");
  opencr_->send_heartbeat(heartbeat_++);

  RCLCPP_INFO(logger, "Wait for IMU re-calibration");
  opencr_->imu_recalibration();
  rclcpp::sleep_for(std::chrono::seconds(3));

  // The OpenCR does not answer while it re-calibrates the IMU, which can take longer than the 3 s above
  // (pa01, 2026-12-10): keep asking for up to 10 s more before giving up.
  bool read_ok = opencr_->read_all();
  for (int i = 0; !read_ok && i < 20; ++i) {
    rclcpp::sleep_for(std::chrono::milliseconds(500));
    read_ok = opencr_->read_all();
  }
  if (!read_ok) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  // Hold the measured pose, clamped into the command limits. A gripper resting one encoder tick
  // past its limit would otherwise be rejected by the limiter on every cycle.
  auto clamp = [this](size_t joint, double value) {
      const auto & limits = info_.joints[joint].command_interfaces[0];
      return std::clamp(value, std::stod(limits.min), std::stod(limits.max));
    };
  const auto positions = opencr_->get_joint_positions();
  auto wheel_positions_at_activation = opencr_->get_wheel_positions();
  if (wheels_reversed_) {
    wheel_positions_at_activation = {
      -wheel_positions_at_activation[0], -wheel_positions_at_activation[1]};
  }
  wheel_position_offsets_ = wheel_positions_at_activation;
  for (size_t i = 0; i < 4; ++i) {
    dxl_joint_commands_[i] = clamp(i + 2, positions[i]);
  }
  dxl_gripper_commands_[0] = clamp(6, opencr_->get_gripper_position());
  std::fill(dxl_wheel_commands_.begin(), dxl_wheel_commands_.end(), 0.0);
  RCLCPP_INFO(logger, "Joints and wheels torque ON");
  if (!opencr_->set_wheel_velocities(dxl_wheel_commands_) ||
      !opencr_->set_joint_positions(dxl_joint_commands_) ||
      !opencr_->set_gripper_position(dxl_gripper_commands_[0]) ||
      !opencr_->joints_torque(opencr::ON) || !opencr_->wheels_torque(opencr::ON)) {
    opencr_->wheels_torque(opencr::OFF);
    opencr_->joints_torque(opencr::OFF);
    return hardware_interface::CallbackReturn::ERROR;
  }
  active_ = true;

  opencr_->send_heartbeat(heartbeat_++);
  RCLCPP_INFO(logger, "Set profile acceleration and velocity to joints");
  opencr_->set_joint_profile_acceleration(joints_acceleration_);
  opencr_->set_joint_profile_velocity(joints_velocity_);

  RCLCPP_INFO(logger, "Set profile acceleration and velocity to gripper");
  opencr_->set_gripper_profile_acceleration(gripper_acceleration_);
  opencr_->set_gripper_profile_velocity(gripper_velocity_);

  RCLCPP_INFO(
    logger, "Set gripper goal current: %d raw (%.3f A). Effective only in Operating Mode 5",
    gripper_goal_current_,
    gripper_goal_current_ * opencr::grippers::CURRENT_UNIT_AMPERE);
  if (!opencr_->set_gripper_current(gripper_goal_current_)) {
    RCLCPP_ERROR(logger, "Failed to write gripper goal current");
  }

  // Runtime change: ros2 param set /turtlebot3manipulationsystem gripper_goal_current <raw>
  //                 (also joints_profile_acceleration / joints_profile_velocity, raw DYNAMIXEL profile units)
  auto node = get_node();
  if (node && !goal_current_cb_) {
    if (!node->has_parameter("gripper_goal_current")) {
      node->declare_parameter<int>("gripper_goal_current", gripper_goal_current_);
    }
    if (!node->has_parameter("joints_profile_acceleration")) {
      node->declare_parameter<int>("joints_profile_acceleration", joints_acceleration_[0]);
    }
    if (!node->has_parameter("joints_profile_velocity")) {
      node->declare_parameter<int>("joints_profile_velocity", joints_velocity_[0]);
    }
    goal_current_cb_ = node->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "joints_profile_acceleration" || p.get_name() == "joints_profile_velocity") {
            const auto v = p.as_int();
            if (v < 0 || v > 32767) {
              result.successful = false;
              result.reason = p.get_name() + " must be 0..32767";
            } else if (p.get_name() == "joints_profile_acceleration") {
              pending_joints_acceleration_ = static_cast<int>(v);
            } else {
              pending_joints_velocity_ = static_cast<int>(v);
            }
            continue;
          }
          if (p.get_name() != "gripper_goal_current") {
            continue;
          }
          const auto v = p.as_int();
          if (v < 0 || v > opencr::grippers::MAX_GOAL_CURRENT) {
            result.successful = false;
            result.reason = "gripper_goal_current must be 0.." +
              std::to_string(opencr::grippers::MAX_GOAL_CURRENT);
          } else {
            pending_goal_current_ = static_cast<int>(v);
          }
        }
        return result;
      });
  }

  // Controllers start from dxl_joint_commands_, so they hold the ready pose after this move.
  if (!arm_ready_positions_.empty()) {
    // With arm_ready_lift_pitch: raise joint4 to that tool pitch, move joints 1-3 with joint4 following
    // (pitch - joint2 - joint3 is linear in the move, so the pitch stays constant), then lower joint4.
    bool moved = true;
    if (!std::isnan(arm_ready_lift_pitch_)) {
      const auto & r = arm_ready_positions_;
      const double p = arm_ready_lift_pitch_;
      const std::vector<double> lift{
        positions[0], positions[1], positions[2], clamp(5, p - positions[1] - positions[2])};
      const std::vector<double> over{r[0], r[1], r[2], clamp(5, p - r[1] - r[2])};
      RCLCPP_INFO(
        logger, "Moving arm to the ready pose with the tool at %.1f deg (joint4 %.3f -> %.3f)",
        p * 180.0 / M_PI, lift[3], over[3]);
      moved = move_arm(lift) && move_arm(over);
    } else {
      RCLCPP_INFO(logger, "Moving arm to the ready pose");
    }
    if (!moved || !move_arm(arm_ready_positions_)) {
      RCLCPP_ERROR(logger, "Lost OpenCR while moving to the ready pose");
      opencr_->wheels_torque(opencr::OFF);
      opencr_->joints_torque(opencr::OFF);
      active_ = false;
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  forget_sent_commands();  // write() resends everything once after activation
  RCLCPP_INFO(logger, "System starting");
  opencr_->play_sound(opencr::SOUND::ASCENDING);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (!active_) {   // already stopped (the pre-shutdown fold, then the lifecycle call)
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  RCLCPP_INFO(logger, "Ready for stop");
  opencr_->set_wheel_velocities({0.0, 0.0});
  if (!arm_rest_positions_.empty()) {
    // Fold the arm before releasing torque so it does not drop. Go through the ready pose first:
    // the straight ready -> rest path clears the base, lidar and camera.
    RCLCPP_INFO(logger, "Folding arm to the rest pose");
    bool folded = opencr_->read_all();
    if (folded && !arm_ready_positions_.empty()) {
      const auto q = opencr_->get_joint_positions();
      double from_ready = 0.0, from_rest = 0.0;
      for (size_t i = 0; i < 4; ++i) {
        from_ready = std::max(from_ready, std::abs(q[i] - arm_ready_positions_[i]));
        from_rest = std::max(from_rest, std::abs(q[i] - arm_rest_positions_[i]));
      }
      if (from_ready > 0.05 && from_rest > 0.05) {
        folded = move_arm(arm_ready_positions_);
      }
    }
    if (!folded || !move_arm(arm_rest_positions_)) {
      RCLCPP_WARN(logger, "Could not fold the arm; releasing torque where it is");
    }
  }
  opencr_->wheels_torque(opencr::OFF);
  opencr_->joints_torque(opencr::OFF);
  opencr_->play_sound(opencr::SOUND::DESCENDING);

  active_ = false;
  RCLCPP_INFO(logger, "System stopped");

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_error(
  const rclcpp_lifecycle::State & state)
{
  return on_deactivate(state);
}

bool TurtleBot3ManipulationSystemHardware::move_arm(const std::vector<double> & goal)
{
  // Stream a cosine-eased joint-space path so the speed does not depend on the Dynamixel profile.
  // The firmware ignores joint goals when heartbeats stop for 0.5 s, so send one every step.
  constexpr double kAverageSpeed = 0.6;  // rad/s for the joint that moves furthest
  constexpr auto kStep = std::chrono::milliseconds(50);
  for (int i = 0; i < 3; ++i) {
    opencr_->send_heartbeat(heartbeat_++);
    std::this_thread::sleep_for(kStep);
  }
  if (!opencr_->read_all()) {
    return false;
  }
  const auto start = opencr_->get_joint_positions();
  double span = 0.0;
  for (size_t i = 0; i < 4; ++i) {
    span = std::max(span, std::abs(goal[i] - start[i]));
  }
  const double duration = std::max(1.0, span / kAverageSpeed);
  const auto t0 = std::chrono::steady_clock::now();
  for (double s = 0.0; s < 1.0; ) {
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    s = t >= duration ? 1.0 : 0.5 - 0.5 * std::cos(M_PI * t / duration);
    for (size_t i = 0; i < 4; ++i) {
      dxl_joint_commands_[i] = start[i] + (goal[i] - start[i]) * s;
    }
    opencr_->send_heartbeat(heartbeat_++);
    if (!opencr_->set_joint_positions(dxl_joint_commands_)) {
      return false;
    }
    std::this_thread::sleep_for(kStep);
  }
  // Let the servos catch up with the last goal.
  for (int k = 0; k < 20; ++k) {
    opencr_->send_heartbeat(heartbeat_++);
    if (!opencr_->read_all()) {
      return false;
    }
    const auto q = opencr_->get_joint_positions();
    double error = 0.0;
    for (size_t i = 0; i < 4; ++i) {
      error = std::max(error, std::abs(q[i] - goal[i]));
    }
    if (error < 0.05) {
      return true;
    }
    std::this_thread::sleep_for(kStep);
  }
  RCLCPP_WARN(logger, "Arm stopped short of the target pose");
  return true;
}

hardware_interface::return_type TurtleBot3ManipulationSystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  RCLCPP_INFO_ONCE(logger, "Start to read wheels and manipulator states");

  std::unique_lock<std::mutex> lock(io_mutex_, std::try_to_lock);
  if (!lock.owns_lock()) {
    return hardware_interface::return_type::OK;  // the arm is being moved to ready or rest
  }
  if (opencr_->read_all() == false) {
    RCLCPP_ERROR(logger, "OpenCR feedback lost");
    return hardware_interface::return_type::ERROR;
  }

  auto wheel_positions = opencr_->get_wheel_positions();
  auto wheel_velocities = opencr_->get_wheel_velocities();
  if (wheels_reversed_) {
    wheel_positions = {-wheel_positions[0], -wheel_positions[1]};
    wheel_velocities = {-wheel_velocities[0], -wheel_velocities[1]};
  }
  for (size_t i = 0; i < wheel_positions.size(); ++i) {
    wheel_positions[i] -= wheel_position_offsets_[i];
  }
  const auto arm_positions = opencr_->get_joint_positions();
  const auto arm_velocities = opencr_->get_joint_velocities();
  std::copy(wheel_positions.begin(), wheel_positions.end(), dxl_positions_.begin());
  std::copy(wheel_velocities.begin(), wheel_velocities.end(), dxl_velocities_.begin());
  std::copy(arm_positions.begin(), arm_positions.end(), dxl_positions_.begin() + 2);
  std::copy(arm_velocities.begin(), arm_velocities.end(), dxl_velocities_.begin() + 2);

  dxl_positions_[6] = opencr_->get_gripper_position();
  dxl_velocities_[6] = opencr_->get_gripper_velocity();

  dxl_positions_[7] = opencr_->get_gripper_position();
  dxl_velocities_[7] = opencr_->get_gripper_velocity();

  gripper_current_ = opencr_->get_gripper_current();

  opencr_sensor_states_[0] = opencr_->get_imu().orientation.x;
  opencr_sensor_states_[1] = opencr_->get_imu().orientation.y;
  opencr_sensor_states_[2] = opencr_->get_imu().orientation.z;
  opencr_sensor_states_[3] = opencr_->get_imu().orientation.w;

  opencr_sensor_states_[4] = opencr_->get_imu().angular_velocity.x;
  opencr_sensor_states_[5] = opencr_->get_imu().angular_velocity.y;
  opencr_sensor_states_[6] = opencr_->get_imu().angular_velocity.z;

  opencr_sensor_states_[7] = opencr_->get_imu().linear_acceleration.x;
  opencr_sensor_states_[8] = opencr_->get_imu().linear_acceleration.y;
  opencr_sensor_states_[9] = opencr_->get_imu().linear_acceleration.z;

  opencr_sensor_states_[10] = opencr_->get_battery().voltage;
  opencr_sensor_states_[11] = opencr_->get_battery().percentage;
  opencr_sensor_states_[12] = opencr_->get_battery().design_capacity;
  opencr_sensor_states_[13] = opencr_->get_battery().present;

  return hardware_interface::return_type::OK;
}

hardware_interface::return_type TurtleBot3ManipulationSystemHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  RCLCPP_INFO_ONCE(logger, "Start to write wheels and manipulator commands");
  std::unique_lock<std::mutex> lock(io_mutex_, std::try_to_lock);
  if (!lock.owns_lock()) {
    return hardware_interface::return_type::OK;  // the arm is being moved to ready or rest
  }
  // Each OpenCR transaction costs one firmware loop, so send only what is due (see the header).
  const auto now = std::chrono::steady_clock::now();
  const auto since = [&now](const std::chrono::steady_clock::time_point & t) {
      return std::chrono::duration<double>(now - t).count();
    };
  if (since(last_heartbeat_) >= heartbeat_period_) {
    opencr_->send_heartbeat(heartbeat_++);
    last_heartbeat_ = now;
  }

  // Wheels every cycle: the drive command must reach the motors without delay.
  const std::vector<double> wheel_commands = wheels_reversed_ ?
    std::vector<double>{-dxl_wheel_commands_[0], -dxl_wheel_commands_[1]} : dxl_wheel_commands_;
  if (opencr_->set_wheel_velocities(wheel_commands) == false) {
    RCLCPP_ERROR(logger, "Can't control wheels");
    return hardware_interface::return_type::ERROR;
  }

  // Arm and gripper goals (two transactions each) only when they move by half an encoder tick or more,
  // and otherwise every arm_refresh_period_. At most one of them is refreshed per cycle.
  constexpr double kHalfTick = M_PI / 4096.0;                                    // rad
  const double kHalfGripperTick = kHalfTick * std::abs(opencr::grippers::RAD_TO_METER);  // m
  bool refreshed = false;
  bool arm_changed = sent_joint_commands_.size() != dxl_joint_commands_.size();
  for (size_t i = 0; !arm_changed && i < dxl_joint_commands_.size(); ++i) {
    arm_changed = std::abs(dxl_joint_commands_[i] - sent_joint_commands_[i]) >= kHalfTick;
  }
  if (arm_changed || since(last_arm_write_) >= arm_refresh_period_) {
    if (opencr_->set_joint_positions(dxl_joint_commands_) == false) {
      RCLCPP_ERROR(logger, "Can't control joints");
      return hardware_interface::return_type::ERROR;
    }
    sent_joint_commands_ = dxl_joint_commands_;
    last_arm_write_ = now;
    refreshed = !arm_changed;
  }
  const bool gripper_changed =
    !gripper_sent_ || std::abs(dxl_gripper_commands_[0] - sent_gripper_command_) >= kHalfGripperTick;
  if (gripper_changed || (!refreshed && since(last_gripper_write_) >= arm_refresh_period_)) {
    if (opencr_->set_gripper_position(dxl_gripper_commands_[0]) == false) {
      RCLCPP_ERROR(logger, "Can't control gripper");
      return hardware_interface::return_type::ERROR;
    }
    sent_gripper_command_ = dxl_gripper_commands_[0];
    gripper_sent_ = true;
    last_gripper_write_ = now;
  }

  const int pending_acc = pending_joints_acceleration_.exchange(-1);
  if (pending_acc >= 0) {
    joints_acceleration_.fill(pending_acc);
    if (!opencr_->set_joint_profile_acceleration(joints_acceleration_)) {
      RCLCPP_ERROR(logger, "Failed to write joint profile acceleration %d", pending_acc);
    }
  }
  const int pending_vel = pending_joints_velocity_.exchange(-1);
  if (pending_vel >= 0) {
    joints_velocity_.fill(pending_vel);
    if (!opencr_->set_joint_profile_velocity(joints_velocity_)) {
      RCLCPP_ERROR(logger, "Failed to write joint profile velocity %d", pending_vel);
    }
  }
  if (pending_acc >= 0 || pending_vel >= 0) {
    RCLCPP_INFO(logger, "Joint profile: acceleration %d, velocity %d", joints_acceleration_[0], joints_velocity_[0]);
  }

  const int pending = pending_goal_current_.exchange(-1);
  if (pending >= 0) {
    gripper_goal_current_ = static_cast<int16_t>(pending);
    if (opencr_->set_gripper_current(gripper_goal_current_)) {
      RCLCPP_INFO(
        logger, "Set gripper goal current: %d raw (%.3f A)", pending,
        pending * opencr::grippers::CURRENT_UNIT_AMPERE);
    } else {
      RCLCPP_ERROR(logger, "Failed to write gripper goal current %d", pending);
    }
  }

  return hardware_interface::return_type::OK;
}

void TurtleBot3ManipulationSystemHardware::forget_sent_commands()
{
  sent_joint_commands_.clear();
  gripper_sent_ = false;
  last_heartbeat_ = last_arm_write_ = last_gripper_write_ = std::chrono::steady_clock::time_point{};
}
}  // namespace turtlebot3_manipulation_hardware
}  // namespace robotis

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  robotis::turtlebot3_manipulation_hardware::TurtleBot3ManipulationSystemHardware,
  hardware_interface::SystemInterface)
