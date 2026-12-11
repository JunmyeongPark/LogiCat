// scan_self_filter: republish the LiDAR scan without the points that fall on the robot itself (inside its box).
// C++ port of yawcomp_localization_kit/tools/scan_self_filter.py. The LiDAR sees parts of the robot behind it; those
// points lie inside the footprint, so collision_monitor would think a contact is 0 s away and AMCL would match them.
// The LiDAR pose in the base frame is read once from /tf_static.
//
// Parameters: src /scan, dst /scan_filtered, base base_footprint, margin 0.02 m,
//             footprint [-0.205, 0.125, -0.16, 0.16] (x_min, x_max, y_min, y_max in the base frame, m)
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "logicat_localization/core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace ll = logicat_localization;
using sensor_msgs::msg::LaserScan;

class ScanSelfFilter : public rclcpp::Node
{
public:
  ScanSelfFilter()
  : Node("scan_self_filter"), buffer_(get_clock())
  {
    const auto src = declare_parameter("src", std::string("/scan"));
    const auto dst = declare_parameter("dst", std::string("/scan_filtered"));
    base_ = declare_parameter("base", std::string("base_footprint"));
    const double margin = declare_parameter("margin", 0.02);
    const auto fp = declare_parameter("footprint", std::vector<double>{-0.205, 0.125, -0.16, 0.16});
    if (fp.size() != 4) {throw std::invalid_argument("footprint must be [x_min, x_max, y_min, y_max]");}
    box_.x0 = fp[0] - margin; box_.x1 = fp[1] + margin; box_.y0 = fp[2] - margin; box_.y1 = fp[3] + margin;
    // the LiDAR mount is a fixed joint: /tf_static only (listening to /tf cost ~23 % of a Pi 4 core in Python)
    listener_ = std::make_shared<tf2_ros::TransformListener>(buffer_, *this, false, tf2_ros::DynamicListenerQoS(),
        tf2_ros::StaticListenerQoS(), tf2_ros::detail::get_default_transform_listener_sub_options(),
        tf2_ros::detail::get_default_transform_listener_static_sub_options(), true);
    pub_ = create_publisher<LaserScan>(dst, rclcpp::SensorDataQoS());
    sub_ = create_subscription<LaserScan>(src, rclcpp::SensorDataQoS(),
        [this](LaserScan::UniquePtr m) {on_scan(std::move(m));});
  }

private:
  void on_scan(LaserScan::UniquePtr m)
  {
    if (!have_pose_) {
      try {
        const auto t = buffer_.lookupTransform(base_, m->header.frame_id, tf2::TimePointZero).transform;
        box_.lx = t.translation.x;
        box_.ly = t.translation.y;
        box_.lyaw = ll::quat_yaw(t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w);
        have_pose_ = true;
        RCLCPP_INFO(get_logger(), "LiDAR in %s: x=%.3f y=%.3f yaw=%.1f deg; removing points inside x[%.3f,%.3f] "
          "y[%.3f,%.3f]", base_.c_str(), box_.lx, box_.ly, box_.lyaw * 180 / ll::kPi, box_.x0, box_.x1, box_.y0,
          box_.y1);
      } catch (const std::exception & e) {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for TF %s -> %s: %s", base_.c_str(),
          m->header.frame_id.c_str(), e.what());
        return;
      }
    }
    const int removed = box_.apply(m->ranges, m->angle_min, m->angle_increment);
    pub_->publish(std::move(m));
    if (++count_ == 1 || count_ % 600 == 0) {
      RCLCPP_INFO(get_logger(), "scan %ld: removed %d self points", count_, removed);
    }
  }

  tf2_ros::Buffer buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<LaserScan>::SharedPtr pub_;
  rclcpp::Subscription<LaserScan>::SharedPtr sub_;
  std::string base_;
  ll::SelfBox box_{};
  bool have_pose_ = false;
  long count_ = 0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanSelfFilter>());
  rclcpp::shutdown();
  return 0;
}
