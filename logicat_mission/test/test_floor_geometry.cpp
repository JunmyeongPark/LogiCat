// floor_to_map (docs 4.4): the map position must come out right even when TF has the wrong camera pitch,
// as long as the floor plane is measured in the real camera frame (the 41 deg wrist-camera mismatch).
#include <gtest/gtest.h>

#include <cmath>

#include "logicat_mission/tasks/floor_geometry.hpp"

using logicat_mission::camera_heading;
using logicat_mission::floor_to_map;

namespace
{
struct V
{
  double x, y, z;
};
V cross(V a, V b) {return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};}
double dot(V a, V b) {return a.x * b.x + a.y * b.y + a.z * b.z;}

// Optical camera axes in the map: x right, y down, z forward; heading psi, pitched down by `pitch`.
struct Camera
{
  V right, down, fwd, t;
};

Camera camera(double psi, double pitch, V t)
{
  Camera c;
  c.fwd = {std::cos(psi) * std::cos(pitch), std::sin(psi) * std::cos(pitch), -std::sin(pitch)};
  c.right = {std::sin(psi), -std::cos(psi), 0.0};
  c.down = cross(c.fwd, c.right);
  c.t = t;
  return c;
}

geometry_msgs::msg::TransformStamped transform(const Camera & c)
{
  // Rotation matrix columns = camera axes in the map -> quaternion
  const double m00 = c.right.x, m01 = c.down.x, m02 = c.fwd.x;
  const double m10 = c.right.y, m11 = c.down.y, m12 = c.fwd.y;
  const double m20 = c.right.z, m21 = c.down.z, m22 = c.fwd.z;
  double qw, qx, qy, qz;
  const double tr = m00 + m11 + m22;
  if (tr > 0) {
    const double s = std::sqrt(tr + 1.0) * 2;
    qw = 0.25 * s; qx = (m21 - m12) / s; qy = (m02 - m20) / s; qz = (m10 - m01) / s;
  } else if (m00 > m11 && m00 > m22) {
    const double s = std::sqrt(1.0 + m00 - m11 - m22) * 2;
    qw = (m21 - m12) / s; qx = 0.25 * s; qy = (m01 + m10) / s; qz = (m02 + m20) / s;
  } else if (m11 > m22) {
    const double s = std::sqrt(1.0 + m11 - m00 - m22) * 2;
    qw = (m02 - m20) / s; qx = (m01 + m10) / s; qy = 0.25 * s; qz = (m12 + m21) / s;
  } else {
    const double s = std::sqrt(1.0 + m22 - m00 - m11) * 2;
    qw = (m10 - m01) / s; qx = (m02 + m20) / s; qy = (m12 + m21) / s; qz = 0.25 * s;
  }
  geometry_msgs::msg::TransformStamped tf;
  tf.transform.translation.x = c.t.x;
  tf.transform.translation.y = c.t.y;
  tf.transform.translation.z = c.t.z;
  tf.transform.rotation.w = qw;
  tf.transform.rotation.x = qx;
  tf.transform.rotation.y = qy;
  tf.transform.rotation.z = qz;
  return tf;
}

// A map point seen by camera c: position in the optical frame and the floor plane there.
geometry_msgs::msg::Point in_camera(const Camera & c, V p)
{
  const V d{p.x - c.t.x, p.y - c.t.y, p.z - c.t.z};
  geometry_msgs::msg::Point r;
  r.x = dot(d, c.right);
  r.y = dot(d, c.down);
  r.z = dot(d, c.fwd);
  return r;
}

std::array<float, 4> floor_plane(const Camera & c)
{
  const V up{0, 0, 1};
  return {static_cast<float>(dot(up, c.right)), static_cast<float>(dot(up, c.down)),
    static_cast<float>(dot(up, c.fwd)), static_cast<float>(c.t.z)};
}
}  // namespace

TEST(FloorGeometry, exact_camera)
{
  const auto cam = camera(0.5, 56.7 * M_PI / 180, {1.0, 2.0, 0.48});
  const V obj{1.3, 2.25, 0.06};
  const auto r = floor_to_map(in_camera(cam, obj), 0.0, floor_plane(cam), transform(cam));
  ASSERT_TRUE(r);
  EXPECT_NEAR(r->x, obj.x, 1e-4);
  EXPECT_NEAR(r->y, obj.y, 1e-4);
  EXPECT_NEAR(r->height, obj.z, 1e-4);
}

TEST(FloorGeometry, tf_pitch_41_deg_wrong)
{
  // Real camera pitched 56.7 deg down, URDF/TF says 15.2 deg (wrist-camera experiment 2026-12-02).
  const auto real = camera(-1.2, 56.7 * M_PI / 180, {0.2, -0.4, 0.48});
  const auto believed = camera(-1.2, 15.2 * M_PI / 180, {0.2, -0.4, 0.45});
  const V obj{0.35, -0.75, 0.05};
  const auto r = floor_to_map(in_camera(real, obj), 0.0, floor_plane(real), transform(believed));
  ASSERT_TRUE(r);
  EXPECT_NEAR(r->x, obj.x, 1e-3);
  EXPECT_NEAR(r->y, obj.y, 1e-3);
  EXPECT_NEAR(r->height, obj.z, 1e-3);
  EXPECT_NEAR(camera_heading(transform(believed)), -1.2, 1e-6);
}

TEST(FloorGeometry, plane_sign_and_scale_do_not_matter)
{
  const auto cam = camera(2.0, 40 * M_PI / 180, {-1.0, 0.5, 0.40});
  const V obj{-1.2, 0.9, 0.0};
  auto plane = floor_plane(cam);
  for (auto & v : plane) {
    v *= -3.0f;
  }
  const auto r = floor_to_map(in_camera(cam, obj), 0.3, plane, transform(cam));
  ASSERT_TRUE(r);
  EXPECT_NEAR(r->x, obj.x, 1e-3);
  EXPECT_NEAR(r->y, obj.y, 1e-3);
  EXPECT_NEAR(r->yaw, 2.3, 1e-6);
}

TEST(FloorGeometry, degenerate_plane)
{
  const auto cam = camera(0.0, 0.5, {0, 0, 0.4});
  EXPECT_FALSE(floor_to_map(in_camera(cam, {0.5, 0, 0}), 0.0, {0.f, 0.f, 0.f, 0.4f}, transform(cam)));
}
