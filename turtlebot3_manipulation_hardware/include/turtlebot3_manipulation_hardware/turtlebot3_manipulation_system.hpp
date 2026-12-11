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

#ifndef TURTLEBOT3_MANIPULATION_HARDWARE__TURTLEBOT3_MANIPULATION_SYSTEM_HPP_
#define TURTLEBOT3_MANIPULATION_HARDWARE__TURTLEBOT3_MANIPULATION_SYSTEM_HPP_

#include <atomic>
#include <chrono>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/context.hpp"
#include "rclcpp/duration.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "turtlebot3_manipulation_hardware/opencr.hpp"
#include "turtlebot3_manipulation_hardware/visibility_control.h"

namespace robotis
{
namespace turtlebot3_manipulation_hardware
{
class TurtleBot3ManipulationSystemHardware
  : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(TurtleBot3ManipulationSystemHardware);

  TURTLEBOT3_MANIPULATION_HARDWARE_PUBLIC
  ~TurtleBot3ManipulationSystemHardware() override;

  TURTLEBOT3_MANIPULATION_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;

  TURTLEBOT3_MANIPULATION_HARDWARE_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  TURTLEBOT3_MANIPULATION_HARDWARE_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  TURTLEBOT3_MANIPULATION_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  TURTLEBOT3_MANIPULATION_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  TURTLEBOT3_MANIPULATION_HARDWARE_PUBLIC
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State & state) override;

  TURTLEBOT3_MANIPULATION_HARDWARE_PUBLIC
  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  TURTLEBOT3_MANIPULATION_HARDWARE_PUBLIC
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool move_arm(const std::vector<double> & goal);

  uint8_t id_;
  std::string usb_port_;
  uint32_t baud_rate_;
  uint8_t heartbeat_;
  std::atomic<bool> active_{false};
  // ros2_control does not call on_deactivate when the launch is stopped with Ctrl+C, and the OpenCR then drops
  // the arm. fold_on_shutdown (default true) folds it from rclcpp's pre-shutdown hook instead, while the process
  // is still alive.
  bool fold_on_shutdown_{true};
  std::optional<rclcpp::PreShutdownCallbackHandle> pre_shutdown_handle_;

  std::array<int32_t, 4> joints_acceleration_;
  std::array<int32_t, 4> joints_velocity_;

  int32_t gripper_acceleration_;
  int32_t gripper_velocity_;
  int16_t gripper_goal_current_{opencr::grippers::GOAL_CURRENT};
  // Set from the ROS parameter callback, applied in write() so serial access stays on one thread; -1 = none.
  std::atomic<int> pending_goal_current_{-1};
  // Joint profile (acceleration, velocity) from joints_profile_acceleration / _velocity, -1 = none: the VLA pick
  // runs with its own (robot_run --acc 20 --vel 150), moves between with the slow one (10, 40).
  std::atomic<int> pending_joints_acceleration_{-1};
  std::atomic<int> pending_joints_velocity_{-1};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr goal_current_cb_;

  std::unique_ptr<OpenCR> opencr_;
  // Held while activation or deactivation moves the arm; read()/write() skip their cycle meanwhile.
  std::mutex io_mutex_;

  // Optional arm poses [rad]: moved to after activation, and folded to before torque off.
  std::vector<double> arm_ready_positions_;
  std::vector<double> arm_rest_positions_;
  // Optional tool pitch [rad, down +] = joint2 + joint3 + joint4 held while joints 1-3 go to the ready pose at
  // startup (joint4 is raised first and lowered last). NaN = one straight move as before.
  double arm_ready_lift_pitch_{std::numeric_limits<double>::quiet_NaN()};

  // Both wheel motors turn opposite to their commands (the Drive Mode reverse bit sits on the left
  // motor instead of the right). Wheel commands and encoder feedback are negated to compensate.
  bool wheels_reversed_{false};

  // write() sends only what is due: every OpenCR transaction waits one firmware loop (about 10 ms with
  // torque off, about 20 ms with torque on), and sending heartbeat + wheels + arm + gripper every cycle
  // (6 transactions) held the 50 Hz loop to about 7 Hz.
  void forget_sent_commands();
  double heartbeat_period_{0.1};    // s; the firmware drops the ROS connection after 0.5 s without one
  double arm_refresh_period_{1.0};  // s; resend unchanged arm and gripper goals this often
  std::chrono::steady_clock::time_point last_heartbeat_{};
  std::chrono::steady_clock::time_point last_arm_write_{};
  std::chrono::steady_clock::time_point last_gripper_write_{};
  std::vector<double> sent_joint_commands_;
  double sent_gripper_command_{0.0};
  bool gripper_sent_{false};

  std::vector<double> dxl_wheel_commands_;
  std::vector<double> dxl_joint_commands_;
  std::vector<double> dxl_gripper_commands_;

  std::vector<double> dxl_positions_;
  std::vector<double> dxl_velocities_;
  // Gripper motor Present Current [A], exported as "effort" of the gripper joint.
  double gripper_current_{0.0};

  // OpenCR wheel encoders may accumulate while ROS is inactive. Subtract the
  // activation sample so ros2_control starts wheel odometry at zero.
  std::array<double, 2> wheel_position_offsets_{};

  std::vector<double> opencr_sensor_states_;
};
}  // namespace turtlebot3_manipulation_hardware
}  // namespace robotis
#endif  // TURTLEBOT3_MANIPULATION_HARDWARE__TURTLEBOT3_MANIPULATION_SYSTEM_HPP_
