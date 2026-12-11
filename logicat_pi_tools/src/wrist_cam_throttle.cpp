// C++ port of tools/wrist_cam_throttle.py: relay the wrist D435 detection topics at a lower rate, as matched
// colour/depth pairs (stamps within slop). The camera keeps its frame rate; only what crosses Wi-Fi is thinned.
// Messages are passed on as shared pointers (no copy, no re-serialisation in Python).
//
//   ros2 run logicat_pi_tools wrist_cam_throttle --ros-args -p hz:=10.0 -p ns:=/camera/wrist_d435 -p out:=/camera/wrist_d435_lo
#include <cmath>
#include <deque>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"

using sensor_msgs::msg::CameraInfo;
using sensor_msgs::msg::CompressedImage;
static const std::string COLOR = "/color/image_raw/compressed";
static const std::string DEPTH = "/aligned_depth_to_color/image_raw/compressedDepth";
static const std::string INFO = "/color/camera_info";

template <class M>
static double stamp(const M &m) { return m->header.stamp.sec + m->header.stamp.nanosec * 1e-9; }

class WristCamThrottle : public rclcpp::Node {
 public:
  WristCamThrottle() : Node("wrist_cam_throttle") {
    auto ns = declare_parameter<std::string>("ns", "/camera/wrist_d435");
    auto out = declare_parameter<std::string>("out", "/camera/wrist_d435_lo");
    hz_ = declare_parameter<double>("hz", 10.0);
    slop_ = declare_parameter<double>("slop", 0.02);
    // reliable publishers match best_effort and reliable subscribers (e.g. detect_server image_reliability:=reliable)
    bool reliable = declare_parameter<bool>("reliable", false);
    auto qos = rclcpp::SensorDataQoS();
    auto out_qos = reliable ? rclcpp::QoS(5).reliable() : rclcpp::QoS(rclcpp::SensorDataQoS());
    pc_ = create_publisher<CompressedImage>(out + COLOR, out_qos);
    pd_ = create_publisher<CompressedImage>(out + DEPTH, out_qos);
    pi_ = create_publisher<CameraInfo>(out + INFO, out_qos);
    sc_ = create_subscription<CompressedImage>(ns + COLOR, qos, [this](CompressedImage::SharedPtr m) {
      colors_.push_back(m);
      if (colors_.size() > 6) colors_.pop_front();
      try_send();
    });
    sd_ = create_subscription<CompressedImage>(ns + DEPTH, qos, [this](CompressedImage::SharedPtr m) {
      depths_.push_back(m);
      if (depths_.size() > 3) depths_.pop_front();
      try_send();
    });
    si_ = create_subscription<CameraInfo>(ns + INFO, qos, [this](CameraInfo::SharedPtr m) { info_ = m; });
    RCLCPP_INFO(get_logger(), "relaying %s -> %s at %g Hz%s", ns.c_str(), out.c_str(), hz_, reliable ? " (reliable)" : "");
  }

 private:
  void try_send() {
    for (auto d = depths_.rbegin(); d != depths_.rend(); ++d) {
      double t = stamp(*d);
      if (t - sent_t_ < 1.0 / hz_ - 0.01) continue;
      CompressedImage::SharedPtr best;
      double gap = 1e9;
      for (auto &c : colors_) {
        double g = std::fabs(stamp(c) - t);
        if (g < gap) { gap = g; best = c; }
      }
      if (best && gap <= slop_) {
        sent_t_ = t;
        pc_->publish(*best);
        pd_->publish(**d);
        if (info_) pi_->publish(*info_);
        return;
      }
    }
  }

  double hz_, slop_, sent_t_ = -1.0;
  std::deque<CompressedImage::SharedPtr> colors_, depths_;
  CameraInfo::SharedPtr info_;
  rclcpp::Publisher<CompressedImage>::SharedPtr pc_, pd_;
  rclcpp::Publisher<CameraInfo>::SharedPtr pi_;
  rclcpp::Subscription<CompressedImage>::SharedPtr sc_, sd_;
  rclcpp::Subscription<CameraInfo>::SharedPtr si_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WristCamThrottle>());
  rclcpp::shutdown();
}
