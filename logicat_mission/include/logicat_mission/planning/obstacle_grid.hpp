// obstacle_grid (pure logic, unit tested): the planning grid of the 2026-12-09 plan (5-2). Three layers on one
// grid, combined, then padded twice:
//   map layer     saved map (/map from map_server), walls and fixed structure. The map is never changed, but a
//                 map blob no larger than `map_movable_max` (a box that stood there when the map was made, 2026-12-11
//                 mission rules: boxes may be gone during the mission) stops counting cell by cell once
//                 `map_clear_passes` LiDAR beams went through it; a hit on it counts it again. Walls, bins and
//                 anything touching them are one big blob and always count.
//   LiDAR layer   obstacles seen by /scan_filtered that the saved map does not have (boxes); a cell is cleared again
//                 after `clear_passes` beams passed through it without a hit
//   camera layer  recorded floor objects lower than the LiDAR (cans, bottles, cartons); the target is left out
// drive grid  = combined layer padded by drive_padding  (A*, re-check while driving, approach pose)
// rotate grid = combined layer padded by rotate_padding (turning on the spot)
// Both paddings are starting values from the footprint and MUST be measured on the robot (plan 5-2).
#pragma once

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "logicat_mission/state/mission_types.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace logicat_mission
{

struct GridParams
{
  double resolution{0.03};       // m per cell (D1: 2-3 cm for A*)
  int occupied_from{65};         // map value >= this: wall
  bool unknown_is_obstacle{false};
  double drive_padding{0.19};    // m, MEASURE: half width 0.158 + margin
  double rotate_padding{0.28};   // m, MEASURE: farthest corner from the wheel axle 0.263 + margin
  double object_radius{0.05};    // m, camera layer disc per floor object
  int clear_passes{3};           // D2: LiDAR 10 Hz, about 0.3 s
  double scan_max_range{3.0};    // m, longer or invalid beams clear up to here and mark nothing
  // Map blobs (8-connected wall cells) whose bounding box is at most this on its longer side may be cleared by the
  // LiDAR (a 21 x 7 cm box, its SLAM blur, any heading: <= 0.30 m; the inner maze walls are 0.42 m and longer and
  // touch the fence). 0 = never clear map cells.
  double map_movable_max{0.35};
  // scans with a beam through such a map cell before it stops counting (10 Hz: 0.5 s); one scan counts once, so a
  // scan smeared by a turn cannot clear a box on its own
  int map_clear_passes{5};
};

class ObstacleGrid
{
public:
  explicit ObstacleGrid(GridParams p = GridParams());

  const GridParams & params() const {return p_;}
  void set_params(const GridParams & p);

  // Map layer. Every grid cell takes the worst map cell it covers. Resets the LiDAR layer if the size changes.
  void set_map(const nav_msgs::msg::OccupancyGrid & map);
  bool has_map() const {return w_ > 0 && h_ > 0;}

  // LiDAR layer: one scan from `sensor` (map frame), beam i at angle_min + i * angle_increment in the sensor frame.
  void add_scan(const Pose2D & sensor, double angle_min, double angle_increment, const std::vector<float> & ranges,
    double range_min, double range_max);
  // Forget what the LiDAR saw (its layer and pass counts; map cells it saw through stay cleared). For "would the way
  // be open without the boxes seen now" (open_without_lidar); call update() after.
  void clear_lidar();
  size_t lidar_cells() const;
  // Camera layer: the floor objects (map frame) that are obstacles now (the target already left out).
  void set_objects(const std::vector<std::pair<double, double>> & xy);

  // Combine the layers and pad them. Call after set_map / add_scan / set_objects before the queries below.
  void update();

  bool drive_free(double x, double y) const;
  bool rotate_free(double x, double y) const;
  bool lethal(double x, double y) const;   // a combined obstacle cell (no padding)
  // Footprint rectangle at `pose` (x -back..front, y +-half_width, plus margin) on the obstacle cells, without
  // padding. Map and LiDAR layers; the camera layer too with `with_objects` (turn_clearance checks objects itself).
  // Used where the robot stands right at an obstacle on purpose: the approach pose and the straight approach to an
  // object or a bin (the drive padding would refuse them; the old Nav2 check was the footprint on lethal cells too).
  bool footprint_clear(const Pose2D & pose, double back, double front, double half_width, double margin,
    bool with_objects = false) const;
  // Backing up (real robot 2026-12-10: the LiDAR barely sees behind, the arm mast blocks half the rear beams, and
  // three backward moves hit a wall). The rear strip of the body (its last `strip` m) plus `rear_margin` behind it,
  // `half_width + side_margin` wide, at `pose`: no map, LiDAR (or with `with_objects` camera) cell under it.
  bool rear_clear(const Pose2D & pose, double back, double half_width, double rear_margin, double side_margin,
    bool with_objects, double strip = 0.05) const;
  // How far the robot at `pose` can back straight up (along -heading) with rear_clear all the way, up to `want`
  // (2 cm steps); 0 when the rear is not clear where it stands. No map: `want`.
  double rear_room(const Pose2D & pose, double want, double back, double half_width, double rear_margin,
    double side_margin, bool with_objects) const;
  // Turning on the spot (real robot 2026-12-10: the turn at the start of a path swept a box beside the robot): from
  // pose.yaw to `to_yaw`, `side` +1 left (counter-clockwise), -1 right, the footprint plus `margin` at every `step`
  // of the turn and at its end stays off map and LiDAR cells (camera cells too with `with_objects`). The heading the
  // robot has now is not checked. No map: true.
  bool turn_clear(const Pose2D & pose, double to_yaw, int side, double back, double front, double half_width,
    double margin, bool with_objects = false, double step = 5.0 * 3.14159265358979323846 / 180.0) const;
  // Camera layer only (recorded floor objects, walls and LiDAR cells not looked at): the footprint plus `margin` at
  // `pose` covers an object cell / the turn of turn_clear sweeps one (its start heading not counted).
  // A LiDAR cell with no map wall cell next to it (a box, not the wall seen a cell off) within the body rectangle plus
  // `margin` at `pose`.
  bool lidar_only_near(const Pose2D & pose, double back, double front, double half_width, double margin) const;
  bool footprint_on_object(const Pose2D & pose, double back, double front, double half_width, double margin) const;
  bool turn_sweeps_object(const Pose2D & pose, double to_yaw, int side, double back, double front, double half_width,
    double margin, double step = 5.0 * 3.14159265358979323846 / 180.0) const;
  // First pose (index >= from) whose cell is not drive-free; nothing if the whole rest is free.
  std::optional<size_t> first_blocked(const std::vector<Pose2D> & poses, size_t from = 0) const;

  // Cells
  int width() const {return w_;}
  int height() const {return h_;}
  double resolution() const {return p_.resolution;}
  bool to_cell(double x, double y, int & cx, int & cy) const;
  void to_world(int cx, int cy, double & x, double & y) const;
  bool drive_free_cell(int cx, int cy) const;
  bool rotate_free_cell(int cx, int cy) const;
  bool lethal_cell(int cx, int cy) const;
  bool lidar_cell(int cx, int cy) const {return in(cx, cy) && lidar_[idx(cx, cy)] != 0;}
  bool map_cell(int cx, int cy) const {return in(cx, cy) && wall(idx(cx, cy));}   // map layer as it counts now
  // A map cell of a movable blob the LiDAR has seen through (it does not count now).
  bool map_cleared_cell(int cx, int cy) const {return in(cx, cy) && !mclear_.empty() && mclear_[idx(cx, cy)] != 0;}
  size_t map_cleared_cells() const;
  // For other grids on the same floor (coverage, other resolution): the square of half side `half` around (x, y).
  // 100 if a LiDAR cell lies in it, 0 if the map cell under (x, y) was cleared by the LiDAR, -128 otherwise (the
  // saved map as it is).
  int live_value(double x, double y, double half) const;
  // Distance [m] from the cell centre to the nearest obstacle cell centre, capped at rotate_padding + 1 cell.
  double clearance_cell(int cx, int cy) const;

  // Debug view: 100 obstacle, 70 inside the drive padding, 30 inside the rotate padding only, 0 free.
  nav_msgs::msg::OccupancyGrid to_msg(const std::string & frame) const;

private:
  bool in(int cx, int cy) const {return cx >= 0 && cy >= 0 && cx < w_ && cy < h_;}
  // Signed turn from `yaw` to `to_yaw` the `side` way (+1 left, -1 right), in (-2 pi, 2 pi).
  static double turn_angle(double yaw, double to_yaw, int side);
  size_t idx(int cx, int cy) const {return static_cast<size_t>(cy) * static_cast<size_t>(w_) + cx;}
  void trace(int x0, int y0, int x1, int y1, bool hit_at_end);
  bool wall(size_t i) const {return map_[i] && (mclear_.empty() || !mclear_[i]);}
  void find_movable();

  GridParams p_;
  int w_{0};
  int h_{0};
  double ox_{0.0};
  double oy_{0.0};
  std::vector<uint8_t> map_;      // 1 wall (saved map)
  std::vector<uint8_t> movable_;  // 1 map cell of a blob small enough to be a box
  std::vector<uint8_t> mclear_;   // 1 movable map cell the LiDAR saw through (does not count)
  std::vector<uint8_t> mpass_;    // scans through a movable map cell since its last hit
  std::vector<uint32_t> mscan_;   // the last scan counted in mpass_
  uint32_t scan_id_{0};
  std::vector<uint8_t> lidar_;    // 1 seen by the LiDAR
  std::vector<uint8_t> passes_;   // beams through a LiDAR cell since its last hit
  std::vector<uint8_t> camera_;   // 1 floor object
  std::vector<float> dist_;       // clearance [m]
  std::vector<std::pair<double, double>> objects_;
};

}  // namespace logicat_mission
