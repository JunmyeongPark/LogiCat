#include "logicat_mission/planning/robot_state.hpp"

#include <cmath>

#include "tf2/exceptions.hpp"

namespace logicat_mission
{

double yaw_of(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

geometry_msgs::msg::Quaternion quaternion_from_yaw(double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw / 2.0);
  q.w = std::cos(yaw / 2.0);
  return q;
}

RobotState::RobotState(rclcpp::Node & node)
: node_(node), last_moving_(0, 0, node.get_clock()->get_clock_type()),
  last_odom_(0, 0, node.get_clock()->get_clock_type())
{
  map_frame_ = node_.declare_parameter("frames.map", map_frame_);
  base_frame_ = node_.declare_parameter("frames.base", base_frame_);
  gripper_joint_ = node_.declare_parameter("grip.joint", gripper_joint_);
  still_linear_ = node_.declare_parameter("pick.still_linear", still_linear_);
  still_angular_ = node_.declare_parameter("pick.still_angular", still_angular_);
  gripper_closed_ = node_.declare_parameter("grip.closed", gripper_closed_);
  empty_margin_ = node_.declare_parameter("grip.empty_margin", empty_margin_);
  open_threshold_ = node_.declare_parameter("grip.open_threshold", open_threshold_);

  tf_ = std::make_shared<tf2_ros::Buffer>(node_.get_clock());
  listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_, &node_, false);

  odom_sub_ = node_.create_subscription<nav_msgs::msg::Odometry>(
    "/odom", rclcpp::SensorDataQoS(), [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      const auto now = node_.now();
      last_odom_ = now;
      const auto & t = m->twist.twist;
      if (std::hypot(t.linear.x, t.linear.y) > still_linear_ || std::fabs(t.angular.z) > still_angular_ ||
      last_moving_.nanoseconds() == 0)
      {
        last_moving_ = now;
      }
    });
  joint_sub_ = node_.create_subscription<sensor_msgs::msg::JointState>(
    "/joint_states", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::JointState::ConstSharedPtr m) {
      for (size_t i = 0; i < m->name.size() && i < m->position.size(); ++i) {
        joints_[m->name[i]] = m->position[i];
      }
    });
  scan_sub_ = node_.create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {scan_ = m;});
}

std::optional<Pose2D> RobotState::pose() const
{
  const auto t = lookup(map_frame_, base_frame_, rclcpp::Time(0, 0, node_.get_clock()->get_clock_type()));
  if (!t) {
    return std::nullopt;
  }
  return Pose2D{t->transform.translation.x, t->transform.translation.y, yaw_of(t->transform.rotation)};
}

std::optional<geometry_msgs::msg::TransformStamped> RobotState::lookup(
  const std::string & target, const std::string & source, const rclcpp::Time & stamp) const
{
  try {
    return tf_->lookupTransform(target, source, stamp, rclcpp::Duration::from_seconds(0.0));
  } catch (const tf2::TransformException &) {
    if (stamp.nanoseconds() != 0) {  // image stamp too old or too new for the buffer: use the latest
      try {
        return tf_->lookupTransform(target, source, tf2::TimePointZero);
      } catch (const tf2::TransformException &) {
      }
    }
    return std::nullopt;
  }
}

bool RobotState::still(double seconds) const
{
  const auto now = node_.now();
  if (last_odom_.nanoseconds() == 0 || (now - last_odom_).seconds() > 0.5) {
    return false;
  }
  return (now - last_moving_).seconds() >= seconds;
}

std::optional<double> RobotState::joint(const std::string & name) const
{
  const auto it = joints_.find(name);
  if (it == joints_.end()) {
    return std::nullopt;
  }
  return it->second;
}

bool RobotState::gripper_holds() const
{
  const auto g = gripper();
  return g && *g > gripper_closed_ + empty_margin_ && *g < open_threshold_;
}

bool RobotState::gripper_empty() const
{
  const auto g = gripper();
  return g && *g <= gripper_closed_ + empty_margin_;
}

}  // namespace logicat_mission
