// flip_guard: keep AMCL near where the robot can be (FlipGuard in core.hpp). Every /amcl_pose is compared with the
// last trusted pose moved by the odometry since (TF odom -> base_footprint, from imu_odom). A pose more than max_xy or
// max_yaw_deg off the prediction `confirm` times in a row is a jump (2026-12-12: the pa10 room is symmetric under a
// half turn and AMCL ended at the mirror pose): the predicted pose goes to /initialpose with a small covariance.
// A /initialpose from anyone else (start pose fit, RViz) starts a new reference.
//
// Parameters: max_xy 0.25 m, max_yaw_deg 25, confirm 2, cov_xy 0.05 m, cov_yaw_deg 5,
//   map_frame map, odom_frame odom, base_frame base_footprint
#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "logicat_localization/core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace ll = logicat_localization;
using PoseCov = geometry_msgs::msg::PoseWithCovarianceStamped;

class FlipGuardNode : public rclcpp::Node
{
public:
  FlipGuardNode()
  : Node("flip_guard"),
    guard_(declare_parameter("max_xy", 0.25), ll::deg2rad(declare_parameter("max_yaw_deg", 25.0)),
      static_cast<int>(declare_parameter("confirm", 2))),
    buffer_(get_clock()), listener_(buffer_)
  {
    cov_xy_ = declare_parameter("cov_xy", 0.05);
    cov_yaw_ = ll::deg2rad(declare_parameter("cov_yaw_deg", 5.0));
    map_frame_ = declare_parameter("map_frame", std::string("map"));
    odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
    base_frame_ = declare_parameter("base_frame", std::string("base_footprint"));
    pub_ = create_publisher<PoseCov>("/initialpose", 10);
    sub_init_ = create_subscription<PoseCov>("/initialpose", 10, [this](PoseCov::ConstSharedPtr) {
          if (own_ > 0) {
            --own_;   // our own correction coming back
            return;
          }
          guard_.reset();
          RCLCPP_INFO(get_logger(), "pose set from outside (/initialpose): new reference from the next AMCL pose");
        });
    sub_amcl_ = create_subscription<PoseCov>("/amcl_pose", 10, [this](PoseCov::ConstSharedPtr m) {on_amcl(*m);});
    RCLCPP_INFO(get_logger(), "flip_guard: AMCL may move at most %.2f m / %.0f deg from the odometry prediction "
      "(%d updates in a row)", get_parameter("max_xy").as_double(), get_parameter("max_yaw_deg").as_double(),
      static_cast<int>(get_parameter("confirm").as_int()));
  }

private:
  void on_amcl(const PoseCov & m)
  {
    geometry_msgs::msg::TransformStamped t;
    try {
      t = buffer_.lookupTransform(odom_frame_, base_frame_, rclcpp::Time(m.header.stamp),
          rclcpp::Duration::from_seconds(0.2));
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "no odometry at the AMCL stamp: %s", e.what());
      return;
    }
    const auto & q = m.pose.pose.orientation;
    const auto & r = t.transform.rotation;
    const ll::Pose2 amcl{m.pose.pose.position.x, m.pose.pose.position.y, ll::quat_yaw(q.x, q.y, q.z, q.w)};
    const ll::Pose2 odom{t.transform.translation.x, t.transform.translation.y, ll::quat_yaw(r.x, r.y, r.z, r.w)};
    const auto back = guard_.step(amcl, odom);
    if (!back) {
      return;
    }
    RCLCPP_WARN(get_logger(), "AMCL jumped: (%.2f, %.2f, %.0f deg) is %.2f m / %.0f deg off the odometry prediction "
      "(%.2f, %.2f, %.0f deg): put back there (jump %d)", amcl.x, amcl.y, amcl.yaw * 180 / ll::kPi,
      guard_.last_error_xy, guard_.last_error_yaw * 180 / ll::kPi, back->x, back->y, back->yaw * 180 / ll::kPi,
      guard_.jumps);
    PoseCov p;
    p.header.stamp = m.header.stamp;
    p.header.frame_id = map_frame_;
    p.pose.pose.position.x = back->x;
    p.pose.pose.position.y = back->y;
    p.pose.pose.orientation.z = std::sin(back->yaw / 2);
    p.pose.pose.orientation.w = std::cos(back->yaw / 2);
    p.pose.covariance[0] = cov_xy_ * cov_xy_;
    p.pose.covariance[7] = cov_xy_ * cov_xy_;
    p.pose.covariance[35] = cov_yaw_ * cov_yaw_;
    ++own_;
    pub_->publish(p);
  }

  ll::FlipGuard guard_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  double cov_xy_{0.05};
  double cov_yaw_{0.087};
  std::string map_frame_, odom_frame_, base_frame_;
  int own_{0};   // our own /initialpose messages not seen back yet
  rclcpp::Publisher<PoseCov>::SharedPtr pub_;
  rclcpp::Subscription<PoseCov>::SharedPtr sub_init_;
  rclcpp::Subscription<PoseCov>::SharedPtr sub_amcl_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FlipGuardNode>());
  rclcpp::shutdown();
  return 0;
}
