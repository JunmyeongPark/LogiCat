// Camera detection -> map position without trusting the arm's FK for pitch and roll (docs 4.4).
// The wrist camera's real pitch differs from the URDF by about 41 deg (wrist-camera experiment 2026-12-02), so
//   - height, pitch and roll come from the floor plane the perception fits in the same depth frame,
//   - only the camera's x, y and heading come from TF (map <- camera); a pitch error about the camera's own
//     x axis does not change the heading.
#pragma once

#include <array>
#include <optional>

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"

namespace logicat_mission
{

struct FloorPoint
{
  double x{0.0};       // map
  double y{0.0};
  double yaw{0.0};     // detection yaw (from the camera's forward direction on the floor) + camera heading
  double height{0.0};  // of the given point above the floor
};

// `plane` = a, b, c, d of a*x + b*y + c*z + d = 0 in the camera optical frame (Detect.floor_plane).
// `position` = a point in the same frame (Detection.position). Returns nullopt for a degenerate plane.
std::optional<FloorPoint> floor_to_map(
  const geometry_msgs::msg::Point & position, double detection_yaw, const std::array<float, 4> & plane,
  const geometry_msgs::msg::TransformStamped & map_from_camera);

// Heading of the camera's forward direction (optical axis plus image-up) projected on the map floor.
double camera_heading(const geometry_msgs::msg::TransformStamped & map_from_camera);

// The fitted plane against TF (issue: bin-look view, 2026-12-10). With the camera looking at a bin from close by the
// fit can take the bin's wall or floor for the floor; floor_to_map then puts tags and objects far off (behind the
// robot). tilt = angle between the plane normal and TF's up direction in the camera frame [rad], height_error =
// |plane distance - TF camera height| [m]. ok = within both limits (and the plane not degenerate).
struct PlaneLimits
{
  double max_tilt{12.0 * 3.14159265358979 / 180.0};   // rad; <= 0: no check (plane always used, as before)
  double max_height_error{0.06};                      // m
};
struct PlaneCheck
{
  bool ok{false};
  double tilt{0.0};
  double height_error{0.0};
};
PlaneCheck check_floor_plane(
  const std::array<float, 4> & plane, const geometry_msgs::msg::TransformStamped & map_from_camera, double max_tilt,
  double max_height_error);

// Camera point -> map with the full TF (no floor plane): x, y of the point itself, height = its map z (floor z = 0),
// yaw as floor_to_map. For AprilTags and when the fitted plane disagrees with TF.
FloorPoint tf_to_map(
  const geometry_msgs::msg::Point & position, double detection_yaw,
  const geometry_msgs::msg::TransformStamped & map_from_camera);

}  // namespace logicat_mission
