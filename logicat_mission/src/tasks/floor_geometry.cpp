#include "logicat_mission/tasks/floor_geometry.hpp"

#include <algorithm>
#include <cmath>

namespace logicat_mission
{

namespace
{
struct V3
{
  double x, y, z;
  V3 operator+(const V3 & o) const {return {x + o.x, y + o.y, z + o.z};}
  V3 operator-(const V3 & o) const {return {x - o.x, y - o.y, z - o.z};}
  V3 operator*(double s) const {return {x * s, y * s, z * s};}
  double dot(const V3 & o) const {return x * o.x + y * o.y + z * o.z;}
  V3 cross(const V3 & o) const {return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};}
  double norm() const {return std::sqrt(dot(*this));}
};

V3 rotate(const geometry_msgs::msg::Quaternion & q, const V3 & v)
{
  // v' = v + 2w (u x v) + 2 u x (u x v), u = (x, y, z)
  const V3 u{q.x, q.y, q.z};
  const V3 t = u.cross(v) * 2.0;
  return v + t * q.w + u.cross(t);
}

// v projected on the plane with unit normal n.
V3 project(const V3 & v, const V3 & n) {return v - n * v.dot(n);}

const V3 kOpticalZ{0.0, 0.0, 1.0};     // optical axis
const V3 kImageUp{0.0, -1.0, 0.0};     // optical y points down in the image
}  // namespace

double camera_heading(const geometry_msgs::msg::TransformStamped & map_from_camera)
{
  const auto & q = map_from_camera.transform.rotation;
  const V3 f = rotate(q, kOpticalZ) + rotate(q, kImageUp);
  return std::atan2(f.y, f.x);
}

std::optional<FloorPoint> floor_to_map(
  const geometry_msgs::msg::Point & position, double detection_yaw, const std::array<float, 4> & plane,
  const geometry_msgs::msg::TransformStamped & map_from_camera)
{
  V3 n{plane[0], plane[1], plane[2]};
  double d = plane[3];
  const double len = n.norm();
  if (len < 1e-6) {
    return std::nullopt;
  }
  n = n * (1.0 / len);
  d /= len;
  if (d < 0.0) {  // normal must point toward the camera (camera above the floor: d > 0)
    n = n * -1.0;
    d = -d;
  }
  const V3 p{position.x, position.y, position.z};
  const double h = n.dot(p) + d;          // height of the point above the floor
  const V3 on_floor = p - n * h;
  const V3 foot = n * -d;                  // floor point under the camera
  V3 fwd = project(kOpticalZ, n) + project(kImageUp, n);
  if (fwd.norm() < 1e-6) {
    return std::nullopt;
  }
  fwd = fwd * (1.0 / fwd.norm());
  const V3 left = n.cross(fwd);
  const double fx = (on_floor - foot).dot(fwd);
  const double fy = (on_floor - foot).dot(left);

  const double heading = camera_heading(map_from_camera);
  const auto & t = map_from_camera.transform.translation;
  FloorPoint r;
  r.x = t.x + std::cos(heading) * fx - std::sin(heading) * fy;
  r.y = t.y + std::sin(heading) * fx + std::cos(heading) * fy;
  r.yaw = std::atan2(std::sin(heading + detection_yaw), std::cos(heading + detection_yaw));
  r.height = h;
  return r;
}

PlaneCheck check_floor_plane(
  const std::array<float, 4> & plane, const geometry_msgs::msg::TransformStamped & map_from_camera, double max_tilt,
  double max_height_error)
{
  PlaneCheck r;
  V3 n{plane[0], plane[1], plane[2]};
  double d = plane[3];
  const double len = n.norm();
  if (len < 1e-6) {
    return r;
  }
  n = n * (1.0 / len);
  d /= len;
  if (d < 0.0) {  // normal toward the camera
    n = n * -1.0;
    d = -d;
  }
  const auto & q = map_from_camera.transform.rotation;
  geometry_msgs::msg::Quaternion inv;
  inv.w = q.w;
  inv.x = -q.x;
  inv.y = -q.y;
  inv.z = -q.z;
  const V3 up = rotate(inv, V3{0.0, 0.0, 1.0});   // map up in the camera frame
  r.tilt = std::acos(std::max(-1.0, std::min(1.0, n.dot(up) / std::max(up.norm(), 1e-9))));
  r.height_error = std::abs(d - map_from_camera.transform.translation.z);
  r.ok = r.tilt <= max_tilt && r.height_error <= max_height_error;
  return r;
}

FloorPoint tf_to_map(
  const geometry_msgs::msg::Point & position, double detection_yaw,
  const geometry_msgs::msg::TransformStamped & map_from_camera)
{
  const auto & t = map_from_camera.transform.translation;
  const V3 p = rotate(map_from_camera.transform.rotation, V3{position.x, position.y, position.z});
  const double heading = camera_heading(map_from_camera);
  FloorPoint r;
  r.x = t.x + p.x;
  r.y = t.y + p.y;
  r.height = t.z + p.z;
  r.yaw = std::atan2(std::sin(heading + detection_yaw), std::cos(heading + detection_yaw));
  return r;
}

}  // namespace logicat_mission
