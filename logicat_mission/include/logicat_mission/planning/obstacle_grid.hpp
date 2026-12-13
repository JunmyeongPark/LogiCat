// obstacle_grid (pure logic, unit tested): the planning grid of the 2026-12-09 plan (5-2). Three layers on one
// grid, combined, then padded twice:
//   map layer     saved map (/map from map_server), walls and fixed structure
//   LiDAR layer   obstacles seen by /scan_filtered that the saved map does not have (boxes); a cell is cleared again
//                 after `clear_passes` beams passed through it without a hit, unless it was hit `persist_hits`
//                 times (then it stays: seen for long = fixed)
//   camera layer  recorded floor objects lower than the LiDAR (cans, bottles, cartons); the target is left out
// drive grid  = combined layer padded by drive_padding  (A*, re-check while driving, approach pose)
// rotate grid = combined layer padded by rotate_padding (turning on the spot)
// Both paddings are starting values from the footprint and MUST be measured on the robot (plan 5-2).
#pragma once

#include <cstdint>
#include <functional>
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
  // A LiDAR cell hit this many times stays (passing beams no longer clear it): what the LiDAR saw for long is a fixed
  // thing (bin fronts, partitions), a pose jitter must not open it (user 2026-12-13). 0 = off (cleared as before).
  int persist_hits{0};
  // Only hits this close to the sensor count toward persist_hits (LiDAR's useful range: farther hits scatter, a 1 deg
  // beam is 1.7 cm wide at 1 m and the pose error grows with the lever arm). Farther hits still mark the cell.
  double persist_range{1.0};
  // A persisted cell is cleared after this many beams pass through it with no hit in between (user 2026-12-13: a
  // picked object or a pose glitch stayed for the whole run). 0 = never (as before).
  int persist_clear_passes{0};
  double scan_max_range{3.0};    // m, longer or invalid beams clear up to here and mark nothing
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
  // Camera layer: the floor objects (map frame) that are obstacles now (the target already left out).
  void set_objects(const std::vector<std::pair<double, double>> & xy);
  // Objects whose padding is ignored right now (the approach target): drawn in to_msg as 99 (cyan in the costmap
  // colour scheme) over their object + drive padding, for RViz only. Empty = nothing drawn.
  void set_ignored(const std::vector<std::pair<double, double>> & xy) {ignored_ = xy;}
  // LiDAR cells within `radius` of these points do not count as obstacles (the target object itself: a standing
  // bottle the LiDAR sees, user 2026-12-13). Applied by update().
  void set_lidar_ignore(const std::vector<std::pair<double, double>> & xy, double radius);
  // Floor not seen yet (unseen(x, y) true, map walls aside) plus `margin` around it is not drive- / rotate-free: a path
  // over explored floor only (grid.carry_seen_only while carrying, user 2026-12-13). Empty function = off. update().
  void set_unseen(std::function<bool(double, double)> unseen, double margin);
  // Cells the robot's footprint has covered (it drove there: passable unless something is there now). With
  // set_driven_only(true) every other cell is not drive- / rotate-free: a path on the way the robot already went
  // (grid.carry_driven_fallback, user 2026-12-13). Kept across updates, cleared with a new map size.
  void mark_driven(const Pose2D & pose, double back, double front, double half_width);
  void set_driven_only(bool on) {driven_only_ = on;}
  bool driven(double x, double y) const;
  // Small LiDAR blobs (8-connected LiDAR cells at least `wall_gap` from map walls, extent <= max_size, at least
  // min_cells cells): centres in map coordinates. A standing object the camera has not recorded yet.
  std::vector<std::pair<double, double>> small_lidar_blobs(double max_size, int min_cells, double wall_gap) const;

  // Combine the layers and pad them. Call after set_map / add_scan / set_objects before the queries below.
  void update();

  bool drive_free(double x, double y) const;
  bool rotate_free(double x, double y) const;
  bool lethal(double x, double y) const;   // a combined obstacle cell (no padding)
  // A map cell (wall / box from the map, no LiDAR, no camera objects) within radius of (x, y)
  bool map_near(double x, double y, double radius) const;
  // Footprint rectangle at `pose` (x -back..front, y +-half_width, plus margin) on the obstacle cells, without
  // padding. Map and LiDAR layers; the camera layer too with `with_objects` (turn_clearance checks objects itself).
  // Used where the robot stands right at an obstacle on purpose: the approach pose and the straight approach to an
  // object or a bin (the drive padding would refuse them; the old Nav2 check was the footprint on lethal cells too).
  bool footprint_clear(const Pose2D & pose, double back, double front, double half_width, double margin,
    bool with_objects = false) const;
  // First pose (index >= from) whose cell is not drive-free; nothing if the whole rest is free.
  std::optional<size_t> first_blocked(const std::vector<Pose2D> & poses, size_t from = 0) const;

  // Cells
  int width() const {return w_;}
  int height() const {return h_;}
  double resolution() const {return p_.resolution;}
  double drive_padding() const {return p_.drive_padding;}
  bool to_cell(double x, double y, int & cx, int & cy) const;
  void to_world(int cx, int cy, double & x, double & y) const;
  bool drive_free_cell(int cx, int cy) const;
  bool rotate_free_cell(int cx, int cy) const;
  bool lethal_cell(int cx, int cy) const;
  bool lidar_cell(int cx, int cy) const {return in(cx, cy) && lidar_[idx(cx, cy)] != 0;}
  // LiDAR cells (not map walls) within `radius` of (x, y), in map coordinates; with min_hits only cells hit that often.
  std::vector<std::pair<double, double>> lidar_points_near(double x, double y, double radius, int min_hits = 0) const;
  // Distance [m] from the cell centre to the nearest obstacle cell centre, capped at rotate_padding + 1 cell.
  double clearance_cell(int cx, int cy) const;

  // Debug view: 100 obstacle, 70 inside the drive padding, 30 inside the rotate padding only, 0 free.
  nav_msgs::msg::OccupancyGrid to_msg(const std::string & frame) const;

private:
  bool in(int cx, int cy) const {return cx >= 0 && cy >= 0 && cx < w_ && cy < h_;}
  size_t idx(int cx, int cy) const {return static_cast<size_t>(cy) * static_cast<size_t>(w_) + cx;}
  void trace(int x0, int y0, int x1, int y1, bool hit_at_end);

  GridParams p_;
  int w_{0};
  int h_{0};
  double ox_{0.0};
  double oy_{0.0};
  std::vector<uint8_t> map_;      // 1 wall
  std::vector<uint8_t> lidar_;    // 1 seen by the LiDAR
  std::vector<uint8_t> passes_;   // beams through a LiDAR cell since its last hit
  std::vector<uint16_t> hits_;    // hits of a LiDAR cell (persist_hits)
  std::vector<uint8_t> camera_;   // 1 floor object
  std::vector<float> dist_;       // clearance [m]
  std::vector<std::pair<double, double>> objects_;
  std::vector<std::pair<double, double>> ignored_;
  std::vector<std::pair<double, double>> lidar_ignore_xy_;
  double lidar_ignore_r_{0.0};
  std::vector<uint8_t> ignore_;   // 1: LiDAR cell not counted (set_lidar_ignore)
  std::function<bool(double, double)> unseen_fn_;
  double unseen_margin_{0.0};
  std::vector<uint8_t> unseen_;   // 1: not seen floor (+ margin): not drive- / rotate-free (set_unseen)
  std::vector<uint8_t> driven_;   // 1: the robot's footprint covered it (mark_driven)
  bool driven_only_{false};
};

}  // namespace logicat_mission
