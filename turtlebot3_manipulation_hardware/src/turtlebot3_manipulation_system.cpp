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
#include <stdexcept>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

#include "turtlebot3_manipulation_hardware/turtlebot3_manipulation_system.hpp"

namespace robotis
{
namespace turtlebot3_manipulation_hardware
{
auto logger = rclcpp::get_logger("turtlebot3_manipulation");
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

  const auto open_tick = info_.hardware_parameters.find("dxl_gripper_open_tick");
  const auto closed_tick = info_.hardware_parameters.find("dxl_gripper_closed_tick");
  if (open_tick != info_.hardware_parameters.end() && closed_tick != info_.hardware_parameters.end()) {
    try {
      opencr_->set_gripper_ticks(std::stoi(open_tick->second), std::stoi(closed_tick->second));
    } catch (const std::exception &) {
      RCLCPP_ERROR(logger, "dxl_gripper_open_tick/closed_tick must be integers");
      return hardware_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO(
      logger, "Gripper ticks: open %s -> %.3f m, closed %s -> %.3f m", open_tick->second.c_str(),
      opencr::grippers::OPEN_METER, closed_tick->second.c_str(), opencr::grippers::CLOSED_METER);
  }

  const auto home_param = info_.hardware_parameters.find("home_pose");
  if (home_param != info_.hardware_parameters.end() && !home_param->second.empty()) {
    std::istringstream stream(home_param->second);
    home_pose_.resize(4);
    for (auto & q : home_pose_) {
      if (!(stream >> q)) {
        RCLCPP_ERROR(logger, "home_pose needs 4 numbers: '%s'", home_param->second.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
    }
  }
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

  return hardware_interface::CallbackReturn::SUCCESS;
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

  // The five driven joints expose Present Current [A] through the effort interface.
  for (size_t i = 0; i < arm_currents_.size(); ++i) {
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i + 2].name, hardware_interface::HW_IF_EFFORT, &arm_currents_[i]));
  }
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
  RCLCPP_INFO(logger, "Ready for start");
  opencr_->send_heartbeat(heartbeat_++);

  RCLCPP_INFO(logger, "Wait for IMU re-calibration");
  opencr_->imu_recalibration();
  rclcpp::sleep_for(std::chrono::seconds(3));

  if (!opencr_->read_all()) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  const auto positions = opencr_->get_joint_positions();
  std::copy_n(positions.begin(), 4, dxl_joint_commands_.begin());
  dxl_gripper_commands_[0] = opencr_->get_gripper_position();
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

  if (!home_pose_.empty()) {
    // Before any controller is active, so a start pose outside the URDF limits cannot stop arm_controller.
    RCLCPP_INFO(
      logger, "Move arm to home pose %.3f %.3f %.3f %.3f (slow profile)",
      home_pose_[0], home_pose_[1], home_pose_[2], home_pose_[3]);
    opencr_->set_joint_profile_velocity(std::array<int32_t, 4>{
      opencr::joints::HOME_PROFILE_VELOCITY, opencr::joints::HOME_PROFILE_VELOCITY,
      opencr::joints::HOME_PROFILE_VELOCITY, opencr::joints::HOME_PROFILE_VELOCITY});
    std::copy_n(home_pose_.begin(), 4, dxl_joint_commands_.begin());
    opencr_->set_joint_positions(dxl_joint_commands_);
    bool reached = false;
    for (int i = 0; i < 200 && !reached; i++) {  // up to 20 s
      rclcpp::sleep_for(std::chrono::milliseconds(100));
      opencr_->send_heartbeat(heartbeat_++);
      if (!opencr_->read_all()) {
        continue;
      }
      const auto now = opencr_->get_joint_positions();
      reached = true;
      for (size_t j = 0; j < 4; j++) {
        reached = reached && std::abs(now[j] - home_pose_[j]) < 0.05;
      }
    }
    if (!reached) {
      RCLCPP_WARN(logger, "Arm did not reach the home pose within 20 s (blocked or out of reach?)");
    }
    opencr_->set_joint_profile_velocity(joints_velocity_);
  }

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
  auto node = get_node();
  if (node && !goal_current_cb_) {
    if (!node->has_parameter("gripper_goal_current")) {
      node->declare_parameter<int>("gripper_goal_current", gripper_goal_current_);
    }
    goal_current_cb_ = node->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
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

  RCLCPP_INFO(logger, "System starting");
  opencr_->play_sound(opencr::SOUND::ASCENDING);

  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn TurtleBot3ManipulationSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!active_) {
    return hardware_interface::CallbackReturn::SUCCESS;
  }
  RCLCPP_INFO(logger, "Ready for stop");
  opencr_->set_wheel_velocities({0.0, 0.0});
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

hardware_interface::return_type TurtleBot3ManipulationSystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  RCLCPP_INFO_ONCE(logger, "Start to read wheels and manipulator states");

  if (opencr_->read_all() == false) {
    RCLCPP_ERROR(logger, "OpenCR feedback lost");
    return hardware_interface::return_type::ERROR;
  }

  const auto wheel_positions = opencr_->get_wheel_positions();
  const auto wheel_velocities = opencr_->get_wheel_velocities();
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

  arm_currents_ = opencr_->get_joint_currents();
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
  opencr_->send_heartbeat(heartbeat_++);

  if (opencr_->set_wheel_velocities(dxl_wheel_commands_) == false) {
    RCLCPP_ERROR(logger, "Can't control wheels");
    return hardware_interface::return_type::ERROR;
  }

  if (opencr_->set_joint_positions(dxl_joint_commands_) == false) {
    RCLCPP_ERROR(logger, "Can't control joints");
    return hardware_interface::return_type::ERROR;
  }

  if (opencr_->set_gripper_position(dxl_gripper_commands_[0]) == false) {
    RCLCPP_ERROR(logger, "Can't control gripper");
    return hardware_interface::return_type::ERROR;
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
}  // namespace turtlebot3_manipulation_hardware
}  // namespace robotis

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  robotis::turtlebot3_manipulation_hardware::TurtleBot3ManipulationSystemHardware,
  hardware_interface::SystemInterface)
