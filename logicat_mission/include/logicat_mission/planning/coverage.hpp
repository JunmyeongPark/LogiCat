// Coverage of the floor by the wrist camera, and frontier goals for the explore phase (docs/mission-flow.md).
//
// CoverageGrid (pure logic, unit tested): on the SLAM map, every scan step marks the floor cells the camera saw,
// cast as rays from the camera position over its horizontal field of view and cut at walls and boxes
// (occupied or unknown map cells). Frontier = free map cells not seen yet that touch seen ones; clusters shorter
// than min_frontier are dropped as in explore_lite (turtlebot3_manipulation_bringup/config/explore.yaml).
// Each frontier cell is scored by what a scan from there would add:
//   cost = distance to the robot [m] - gain * unseen floor within reach [m^2] / reach [m]
// (reach = the farthest point of the view polygon).
// and the goal stands `standoff` back from it, facing the unseen floor.
// CoverageMap wraps it for planning_master: /map in, /coverage out (OccupancyGrid: walls 100, seen floor 0,
// not seen -1, so explore_lite or RViz can read it), FrontierSource for target_planner.
#pragma once

#include <optional>
#include <utility>
#include <vector>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

struct CoverageParams
{
  // Floor the wrist camera sees in the observation pose, as a polygon in the camera's ground frame (x forward
  // along the camera heading, y left, origin = the point on the floor under the camera) [m]. Measured 2026-12-04
  // on the robot (team): camera 0.453 m above the floor, optical axis 57.6 deg down, colour 69 x 42 deg ->
  // trapezoid 0.091..0.610 m ahead, half width 0.295 near and 0.485 far; the closed jaw hides the near right
  // part (image u > 400 px, v > 250 px -> right of 8.6 deg and nearer than 0.278 m).
  std::vector<std::pair<double, double>> view{
    {0.091, 0.295}, {0.091, -0.065}, {0.278, -0.080}, {0.278, -0.365}, {0.610, -0.485}, {0.610, 0.485}};
  // Same in the drive pose (camera 0.378 m high, 27.8 deg down by FK, colour 69 x 42 deg): floor from 0.33 m ahead of
  // the camera, cut at 1.0 m (detection range while driving; measure on the robot). Jaw not measured in this pose.
  std::vector<std::pair<double, double>> drive_view{{0.331, 0.323}, {0.331, -0.323}, {1.0, -0.73}, {1.0, 0.73}};
  // Floor counts as seen only this far inside the polygon (about an object radius): an object whose centre was
  // just outside the image must not sit on "seen" floor.
  double view_margin{0.03};
  int free_below{50};            // map value [0, free_below): free floor
  int occupied_from{65};         // map value >= occupied_from: wall / box (Nav2 lethal threshold)
  double min_frontier{0.35};     // m of frontier length (robot width 0.32 m), as explore.yaml
  double gain{1.0};              // weight of frontier length in the cost
  double standoff{0.40};         // m: stand up to this far before the frontier, facing it
  double min_standoff{0.15};     // m: not closer (the view starts ~0.06 m ahead of base_link)
  double skip_radius{0.3};       // m: goals near an unreachable goal are not offered again
  // Robot footprint at a goal (nav2.yaml: x -0.21..0.10, y +-0.158 about base_link) plus a margin: the goal
  // must fit facing the frontier, as /is_path_valid will check it.
  double footprint_back{0.21};
  double footprint_front{0.10};
  double footprint_half_width{0.158};
  double footprint_margin{0.02};
  double goal_seen_fraction{0.6};  // of the footprint on seen floor (the front half always)
};

class CoverageGrid
{
public:
  explicit CoverageGrid(CoverageParams p = CoverageParams()) : p_(p) {}

  // New SLAM map. Seen cells are kept across map updates (moved by world position when the map grows).
  void set_map(const nav_msgs::msg::OccupancyGrid & map);
  bool has_map() const {return !map_.data.empty();}

  // One camera view: camera position and heading on the map floor.
  void mark_view(double x, double y, double heading, bool drive = false);
  // The robot stands here (scan pose): its footprint counts as seen.
  void mark_footprint(const Pose2D & robot);
  // Next frontier goal (stand-off pose facing the frontier), or nothing.
  std::optional<Pose2D> next_frontier(const Pose2D & robot) const;
  void skip(const Pose2D & goal) {skipped_.push_back(goal);}
  // A* on the map for the robot centre: cells at least `inflation` from walls, boxes and unknown cells, relaxed
  // within `goal_radius` of the goal (the goal stands right at an object or a bin). Empty if no path.
  std::vector<std::pair<double, double>> static_path(
    const Pose2D & from, const Pose2D & to, double inflation = 0.158, double goal_radius = 0.30) const;

  // Point in the camera ground frame inside the view polygon (with the margin).
  bool view_contains(double f, double l) const {return in_view(f, l);}
  // walls 100, seen floor 0, not seen -1
  nav_msgs::msg::OccupancyGrid to_msg() const;
  size_t seen_cells() const;

private:
  bool cell(double x, double y, int & cx, int & cy) const;
  std::pair<double, double> unseen_around(int cx, int cy) const;
  bool fits(double x, double y, double yaw) const;
  bool in_view(double f, double l, bool drive = false) const;   // camera ground frame, with the margin
  bool line_of_sight(double x0, double y0, double x1, double y1) const;
  double reach() const;
  int value(int cx, int cy) const {return map_.data[cy * width() + cx];}
  bool free(int cx, int cy) const;
  bool seen(int cx, int cy) const {return seen_[cy * width() + cx] != 0;}
  int width() const {return static_cast<int>(map_.info.width);}
  int height() const {return static_cast<int>(map_.info.height);}
  double wx(int cx) const {return map_.info.origin.position.x + (cx + 0.5) * map_.info.resolution;}
  double wy(int cy) const {return map_.info.origin.position.y + (cy + 0.5) * map_.info.resolution;}

  CoverageParams p_;
  nav_msgs::msg::OccupancyGrid map_;
  std::vector<uint8_t> seen_;
  std::vector<Pose2D> skipped_;
};

class CoverageMap : public FrontierSource
{
public:
  CoverageMap(rclcpp::Node & node, RobotState & robot);

  // Called by search for every scan step with a valid floor plane.
  void add_view(const geometry_msgs::msg::TransformStamped & map_from_camera, bool drive = false);

  std::optional<Pose2D> next_frontier(const Pose2D & robot) const override {return grid_.next_frontier(robot);}
  std::vector<std::pair<double, double>> path_without_objects(const Pose2D & a, const Pose2D & b) const override
  {
    return grid_.static_path(a, b);
  }
  void skip(const Pose2D & goal) override;

private:
  rclcpp::Node & node_;
  RobotState & robot_;
  CoverageGrid grid_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr coverage_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace logicat_mission
