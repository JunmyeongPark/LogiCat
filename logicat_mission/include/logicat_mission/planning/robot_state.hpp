// What the modules need to know about the robot right now: pose in the map (TF), whether the base stands
// still (/odom), joint positions (/joint_states, gripper included) and the latest /scan.
// One instance in planning_master, shared by reference. planning_master owns the subscriptions and the TF listener
// (master rule): its callbacks only store the messages, and its tick hands them over here (on_odom, on_joints, on_scan).
#pragma once

#include <map>
#include <memory>
#include <optional>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace logicat_mission
{

class RobotState
{
public:
  explicit RobotState(rclcpp::Node & node);

  const std::string & map_frame() const {return map_frame_;}
  const std::string & base_frame() const {return base_frame_;}
  tf2_ros::Buffer & tf() {return *tf_;}

  // map -> base_link now (latest available).
  std::optional<Pose2D> pose() const;
  // Transform target <- source at `stamp` (zero = latest).
  std::optional<geometry_msgs::msg::TransformStamped> lookup(
    const std::string & target, const std::string & source, const rclcpp::Time & stamp) const;

  // Latest messages, handed over by planning_master's tick.
  void on_odom(const nav_msgs::msg::Odometry & m, const rclcpp::Time & received);
  void on_joints(const sensor_msgs::msg::JointState & m);
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr m) {scan_ = std::move(m);}
  std::shared_ptr<tf2_ros::Buffer> tf_buffer() const {return tf_;}

  // Base slower than pick.still (linear, angular) for at least `seconds` (docs 4.5).
  bool still(double seconds) const;
  std::optional<double> joint(const std::string & name) const;
  std::optional<double> gripper() const {return joint(gripper_joint_);}
  // Gripper between closed + empty_margin and open_threshold: something is between the jaws (D7).
  bool gripper_holds() const;
  // Gripper at most closed + empty_margin: the jaws closed on nothing (grip.lost, pick check).
  bool gripper_empty() const;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan() const {return scan_;}

private:
  rclcpp::Node & node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string map_frame_{"map"};
  std::string base_frame_{"base_link"};
  std::string gripper_joint_{"gripper_left_joint"};
  double still_linear_{0.005};
  double still_angular_{0.01};
  double gripper_closed_{-0.010};   // real command lower limit (mission.yaml grip.closed, -0.010 since 12-11)
  double empty_margin_{0.002};
  double open_threshold_{0.020};   // below the open command 0.0215 (mission.yaml grip.open_threshold)

  std::map<std::string, double> joints_;
  rclcpp::Time last_moving_;
  rclcpp::Time last_odom_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
};

// Yaw of a quaternion message.
double yaw_of(const geometry_msgs::msg::Quaternion & q);
geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw);

}  // namespace logicat_mission
