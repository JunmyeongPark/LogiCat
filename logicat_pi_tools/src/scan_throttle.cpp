// C++ port of yawcomp_localization_kit/tools/scan_throttle.py: pass /scan_filtered on to /scan_amcl at a fixed
// average rate (by scan stamp), so AMCL (update_min_d = update_min_a = 0) updates on a clock instead of on motion.
//
//   ros2 run logicat_pi_tools scan_throttle --ros-args -p hz:=4.0
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class ScanThrottle : public rclcpp::Node {
 public:
  ScanThrottle() : Node("scan_throttle") {
    hz_ = declare_parameter<double>("hz", 4.0);
    auto in = declare_parameter<std::string>("input", "/scan_filtered");
    out_ = declare_parameter<std::string>("output", "/scan_amcl");
    period_ = 1.0 / hz_;
    pub_ = create_publisher<sensor_msgs::msg::LaserScan>(out_, rclcpp::SensorDataQoS());
    sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        in, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::UniquePtr m) {
          double t = m->header.stamp.sec + m->header.stamp.nanosec * 1e-9;
          ++n_in_;
          if (due_ < 0) due_ = t;
          if (t >= due_ - 0.03) {  // half a scan period early is still "on time"
            pub_->publish(std::move(m));
            ++n_out_;
            due_ += period_;
            if (due_ < t) due_ = t + period_;  // fell behind (scan gap): restart the clock
          }
        });
    timer_ = create_wall_timer(std::chrono::seconds(10), [this] {
      RCLCPP_INFO(get_logger(), "%.1f Hz in -> %.1f Hz out (%s)", n_in_ / 10.0, n_out_ / 10.0, out_.c_str());
      n_in_ = n_out_ = 0;
    });
    RCLCPP_INFO(get_logger(), "%s -> %s at %g Hz", in.c_str(), out_.c_str(), hz_);
  }

 private:
  double hz_, period_, due_ = -1;
  int n_in_ = 0, n_out_ = 0;
  std::string out_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanThrottle>());
  rclcpp::shutdown();
}
