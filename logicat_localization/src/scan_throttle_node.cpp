// scan_throttle: pass /scan_filtered on to /scan_amcl at a fixed average rate, so AMCL (update_min_d/a = 0) updates
// on a clock instead of on motion. C++ port of yawcomp_localization_kit/tools/scan_throttle.py. With a 10 Hz LiDAR,
// 4 Hz is reached on average (alternately every 2nd and 3rd scan, 0.2 / 0.3 s).
//
// Parameters: hz 4.0, input /scan_filtered, output /scan_amcl
#include <memory>
#include <string>

#include "logicat_localization/core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

using sensor_msgs::msg::LaserScan;

class ScanThrottleNode : public rclcpp::Node
{
public:
  ScanThrottleNode()
  : Node("scan_throttle"), throttle_(declare_parameter("hz", 4.0))
  {
    const auto in = declare_parameter("input", std::string("/scan_filtered"));
    out_ = declare_parameter("output", std::string("/scan_amcl"));
    pub_ = create_publisher<LaserScan>(out_, rclcpp::SensorDataQoS());
    sub_ = create_subscription<LaserScan>(in, rclcpp::SensorDataQoS(), [this](LaserScan::UniquePtr m) {
          ++n_in_;
          if (throttle_.pass(m->header.stamp.sec + m->header.stamp.nanosec * 1e-9)) {
            pub_->publish(std::move(m));
            ++n_out_;
          }
        });
    timer_ = create_wall_timer(std::chrono::seconds(10), [this]() {
          RCLCPP_INFO(get_logger(), "%.1f Hz in -> %.1f Hz out (%s)", n_in_ / 10.0, n_out_ / 10.0, out_.c_str());
          n_in_ = n_out_ = 0;
        });
    RCLCPP_INFO(get_logger(), "%s -> %s at %g Hz", in.c_str(), out_.c_str(), get_parameter("hz").as_double());
  }

private:
  logicat_localization::ScanThrottle throttle_;
  std::string out_;
  long n_in_ = 0, n_out_ = 0;
  rclcpp::Publisher<LaserScan>::SharedPtr pub_;
  rclcpp::Subscription<LaserScan>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanThrottleNode>());
  rclcpp::shutdown();
  return 0;
}
