// imu_odom: odom -> base_footprint from the wheel distance and the gyro rotation (A-1), with yaw_compensation (A-2,
// psi = psi_gyro + delta, delta from the LiDAR wall direction or AMCL). C++ port of
// yawcomp_localization_kit/tools/imu_odom.py (live part; the --bag analysis and the old A-2 drift corrector stay in
// Python). The robot's wheel controller must not publish odom -> base_footprint itself.
//
// Parameters (Python flag in brackets):
//   imu_topic /imu (--imu-topic), gyro_axis z (--gyro-axis), scan_topic /scan_filtered (--scan-topic)
//   bias_time 2.0 s (--bias-time), gain 1.0 (--gain), odom_frame odom, base_frame base_footprint, publish_tf true (not --no-tf)
//   yawcomp off|lidar|amcl (--yawcomp), yc_gain 0.1, yc_max_jump_deg 5.0, yc_max_rate 0.15 rad/s, yc_deskew -1.0
//   publish_odom_topic false: also publish nav_msgs/Odometry on /odom_imu (the Python node always did; nothing in
//   LogiCat reads it, the TF carries the same pose)
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "logicat_localization/core.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

namespace ll = logicat_localization;

static double to_sec(const builtin_interfaces::msg::Time & t) {return t.sec + t.nanosec * 1e-9;}

class ImuOdomNode : public rclcpp::Node
{
public:
  ImuOdomNode()
  : Node("imu_odom"),
    core_(declare_parameter("bias_time", 2.0), declare_parameter("gain", 1.0))
  {
    const auto imu_topic = declare_parameter("imu_topic", std::string("/imu"));
    axis_ = declare_parameter("gyro_axis", std::string("z"));
    odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
    base_frame_ = declare_parameter("base_frame", std::string("base_footprint"));
    const bool tf_on = declare_parameter("publish_tf", true);
    const bool topic_on = declare_parameter("publish_odom_topic", false);
    const auto yawcomp = declare_parameter("yawcomp", std::string("off"));
    const auto scan_topic = declare_parameter("scan_topic", std::string("/scan_filtered"));
    const double yc_gain = declare_parameter("yc_gain", 0.1);
    const double yc_jump = declare_parameter("yc_max_jump_deg", 5.0);
    const double yc_rate = declare_parameter("yc_max_rate", 0.15);
    const double yc_deskew = declare_parameter("yc_deskew", -1.0);
    bias_time_ = get_parameter("bias_time").as_double();
    if (axis_ != "x" && axis_ != "y" && axis_ != "z") {
      throw std::invalid_argument("gyro_axis must be x, y or z");
    }

    if (tf_on) {tfb_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);}
    if (topic_on) {pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom_imu", 20);}
    sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
          const auto & g = m->angular_velocity;
          core_.imu(to_sec(m->header.stamp), axis_ == "z" ? g.z : axis_ == "y" ? g.y : g.x);
        });
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>("/odom", 50,
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {on_odom(*m);});
    status_timer_ = create_wall_timer(std::chrono::seconds(5), [this]() {status();});

    if (yawcomp == "lidar" || yawcomp == "amcl") {
      yc_ = std::make_unique<ll::YawComp>(core_, yawcomp == "lidar" ? ll::YawComp::Ref::kLidar : ll::YawComp::Ref::kAmcl,
          yc_gain, ll::deg2rad(yc_jump), 0.35, yc_rate, yc_deskew);
      if (yawcomp == "lidar") {
        sub_scan_ = create_subscription<sensor_msgs::msg::LaserScan>(scan_topic, rclcpp::SensorDataQoS(),
            [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
              yc_->scan(to_sec(m->header.stamp), m->ranges, m->angle_min, m->angle_increment, m->range_min,
                m->range_max, m->time_increment);
            });
      } else {
        sub_amcl_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>("/amcl_pose", 10,
            [this](geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr m) {
              const auto & q = m->pose.pose.orientation;
              yc_->amcl(to_sec(m->header.stamp), ll::quat_yaw(q.x, q.y, q.z, q.w));
            });
      }
      RCLCPP_INFO(get_logger(), "A-2 yaw compensation on (reference %s, gain %g, max jump %g deg, deskew %g)",
        yawcomp.c_str(), yc_gain, yc_jump, yc_deskew);
    } else if (yawcomp != "off") {
      throw std::invalid_argument("yawcomp must be off, lidar or amcl");
    }
    if (tf_on) {
      RCLCPP_INFO(get_logger(), "publishing TF %s -> %s: make sure the wheel controller does not (odom_tf off)",
        odom_frame_.c_str(), base_frame_.c_str());
    }
  }

private:
  void on_odom(const nav_msgs::msg::Odometry & m)
  {
    const auto & p = m.pose.pose;
    const bool ok = core_.wheel_step(to_sec(m.header.stamp), p.position.x, p.position.y,
        ll::quat_yaw(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
        m.twist.twist.linear.x, m.twist.twist.angular.z);
    if (!ok) {
      if (!warned_ && core_.have_wheel() && !core_.bias()) {
        RCLCPP_INFO(get_logger(), "measuring gyro bias (%.0f s): keep the robot still", bias_time_);
        warned_ = true;
      }
      return;
    }
    const double yaw = core_.yaw(), qz = std::sin(yaw / 2), qw = std::cos(yaw / 2);
    if (pub_) {
      nav_msgs::msg::Odometry o;
      o.header.stamp = m.header.stamp;
      o.header.frame_id = odom_frame_;
      o.child_frame_id = base_frame_;
      o.pose.pose.position.x = core_.x();
      o.pose.pose.position.y = core_.y();
      o.pose.pose.orientation.z = qz;
      o.pose.pose.orientation.w = qw;
      o.pose.covariance = m.pose.covariance;
      o.twist.twist.linear.x = m.twist.twist.linear.x;
      o.twist.twist.angular.z = core_.wz();
      o.twist.covariance = m.twist.covariance;
      pub_->publish(o);
    }
    if (tfb_) {
      geometry_msgs::msg::TransformStamped tr;
      tr.header.stamp = m.header.stamp;
      tr.header.frame_id = odom_frame_;
      tr.child_frame_id = base_frame_;
      tr.transform.translation.x = core_.x();
      tr.transform.translation.y = core_.y();
      tr.transform.rotation.z = qz;
      tr.transform.rotation.w = qw;
      tfb_->sendTransform(tr);
    }
    if (++n_ == 1) {
      RCLCPP_INFO(get_logger(), "running: gyro bias %+.5f rad/s", *core_.bias());
    }
  }

  void status()
  {
    if (!core_.ready()) {return;}
    const double d = ll::wrap(core_.yaw() - core_.wheel_yaw());
    RCLCPP_INFO(get_logger(), "IMU odom (%+.3f, %+.3f, %+.1f deg)  wheel (%+.3f, %+.3f, %+.1f deg)  heading diff "
      "%+.1f deg  bias %+.5f", core_.x(), core_.y(), core_.yaw() * 180 / ll::kPi, core_.wheel_x(), core_.wheel_y(),
      core_.wheel_yaw() * 180 / ll::kPi, d * 180 / ll::kPi, *core_.bias());
    if (yc_ && yc_->delta()) {
      RCLCPP_INFO(get_logger(), "yaw compensation: delta %+.2f deg, used %d, dropped jump %d / no walls %d",
        *yc_->delta() * 180 / ll::kPi, yc_->n_used, yc_->n_jump, yc_->n_quality);
    }
  }

  ll::ImuOdom core_;
  std::unique_ptr<ll::YawComp> yc_;
  std::string axis_, odom_frame_, base_frame_;
  double bias_time_ = 2.0;
  bool warned_ = false;
  long n_ = 0;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tfb_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_amcl_;
  rclcpp::TimerBase::SharedPtr status_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImuOdomNode>());
  rclcpp::shutdown();
  return 0;
}
