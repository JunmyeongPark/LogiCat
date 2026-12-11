// C++ port of yawcomp_localization_kit/tools/scan_self_filter.py (same behaviour, less Pi CPU).
// Republish /scan without the points that fall on the robot itself: every reading whose point lands inside the
// footprint box (+ margin) in base_footprint becomes inf, published on /scan_filtered. The LiDAR pose is read once
// from /tf_static (a fixed joint), so URDF changes are picked up; /tf is not subscribed (100+ Hz, costly on a Pi).
//
//   ros2 run logicat_pi_tools scan_self_filter --ros-args -p src:=/scan -p footprint:="[-0.205,0.125,-0.16,0.16]"
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/buffer.hpp"

class ScanSelfFilter : public rclcpp::Node {
 public:
  ScanSelfFilter() : Node("scan_self_filter"), buffer_(get_clock()) {
    auto src = declare_parameter<std::string>("src", "/scan");
    auto dst = declare_parameter<std::string>("dst", "/scan_filtered");
    base_ = declare_parameter<std::string>("base", "base_footprint");
    double margin = declare_parameter<double>("margin", 0.02);
    // nav2.yaml footprint: x_min, x_max, y_min, y_max in base_footprint
    auto fp = declare_parameter<std::vector<double>>("footprint", {-0.205, 0.125, -0.16, 0.16});
    if (fp.size() != 4) throw std::runtime_error("footprint must be 4 numbers (x_min x_max y_min y_max)");
    box_ = {fp[0] - margin, fp[1] + margin, fp[2] - margin, fp[3] + margin};
    tf_sub_ = create_subscription<tf2_msgs::msg::TFMessage>(
        "/tf_static", rclcpp::QoS(100).transient_local().reliable(), [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m) {
          for (const auto &t : m->transforms) buffer_.setTransform(t, "tf_static", true);
        });
    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(dst, rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        src, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::UniquePtr m) { on_scan(std::move(m)); });
  }

 private:
  bool lidar_pose(const std::string &frame) {
    if (have_pose_) return true;
    try {
      auto t = buffer_.lookupTransform(base_, frame, tf2::TimePointZero).transform;
      const auto &q = t.rotation;
      lyaw_ = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
      lx_ = t.translation.x;
      ly_ = t.translation.y;
      have_pose_ = true;
      RCLCPP_INFO(get_logger(), "LiDAR in %s: x=%.3f y=%.3f yaw=%.1f deg; removing points inside x[%.3f,%.3f] y[%.3f,%.3f]",
                  base_.c_str(), lx_, ly_, lyaw_ * 180.0 / M_PI, box_[0], box_[1], box_[2], box_[3]);
    } catch (const tf2::TransformException &e) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "waiting for TF %s -> %s: %s", base_.c_str(),
                           frame.c_str(), e.what());
    }
    return have_pose_;
  }

  void on_scan(sensor_msgs::msg::LaserScan::UniquePtr m) {
    if (!lidar_pose(m->header.frame_id)) return;
    const size_t n = m->ranges.size();
    if (cos_.size() != n || angle_min_ != m->angle_min || angle_inc_ != m->angle_increment) {
      cos_.resize(n);  // beam directions are fixed for a LiDAR: compute them once
      sin_.resize(n);
      for (size_t i = 0; i < n; ++i) {
        double a = m->angle_min + i * m->angle_increment + lyaw_;
        cos_[i] = std::cos(a);
        sin_[i] = std::sin(a);
      }
      angle_min_ = m->angle_min;
      angle_inc_ = m->angle_increment;
    }
    int removed = 0;
    for (size_t i = 0; i < n; ++i) {
      float r = m->ranges[i];
      if (!std::isfinite(r)) continue;
      double x = lx_ + r * cos_[i], y = ly_ + r * sin_[i];
      if (x > box_[0] && x < box_[1] && y > box_[2] && y < box_[3]) {
        m->ranges[i] = std::numeric_limits<float>::infinity();
        ++removed;
      }
    }
    pub_->publish(std::move(m));
    if (++count_ == 1 || count_ % 600 == 0) RCLCPP_INFO(get_logger(), "scan %ld: removed %d self points", count_, removed);
  }

  std::string base_;
  std::vector<double> box_;
  tf2_ros::Buffer buffer_;
  bool have_pose_ = false;
  double lx_ = 0, ly_ = 0, lyaw_ = 0;
  std::vector<double> cos_, sin_;
  float angle_min_ = 0, angle_inc_ = 0;
  long count_ = 0;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanSelfFilter>());
  rclcpp::shutdown();
}
