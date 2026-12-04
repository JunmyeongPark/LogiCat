// Coverage of the floor by the wrist camera, and frontier goals for the explore phase (docs/mission-flow.md).
//
// CoverageGrid (pure logic, unit tested): on the SLAM map, every scan step marks the floor cells the camera saw,
// cast as rays from the camera position over its horizontal field of view and cut at walls and boxes
// (occupied or unknown map cells). Frontier = free map cells not seen yet that touch seen ones; clusters shorter
// than min_frontier are dropped as in explore_lite (turtlebot3_manipulation_bringup/config/explore.yaml).
// Each frontier cell is scored by what a scan from there would add:
//   cost = distance to the robot [m] - gain * unseen floor within range_max [m^2] / range_max [m]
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
  // The coverage cone must lie inside the cone where objects are detected reliably, with a margin of about an
  // object radius: floor counted as seen must not hide an object whose centre was just outside the detection.
  double half_fov{0.49};         // rad (28 deg); D435 colour is ~69 deg wide, detection near the edge is partial
  double range_min{0.15};        // m from the camera: closer floor is not in the image
  double range_max{0.8};         // m: below the reliable detection range (measure it on the robot)
  int free_below{50};            // map value [0, free_below): free floor
  int occupied_from{65};         // map value >= occupied_from: wall / box (Nav2 lethal threshold)
  double min_frontier{0.35};     // m of frontier length (robot width 0.32 m), as explore.yaml
  double gain{1.0};              // weight of frontier length in the cost
  double standoff{0.45};         // m: stand up to this far before the frontier, facing it
  double min_standoff{0.27};     // m: not closer (camera 0.12 ahead of base_link sees from range_min 0.15)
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
  void mark_view(double x, double y, double heading);
  // The robot stands here (scan pose): its footprint counts as seen.
  void mark_footprint(const Pose2D & robot);
  // Next frontier goal (stand-off pose facing the frontier), or nothing.
  std::optional<Pose2D> next_frontier(const Pose2D & robot) const;
  void skip(const Pose2D & goal) {skipped_.push_back(goal);}
  // A* on the map for the robot centre: cells at least `inflation` from walls, boxes and unknown cells, relaxed
  // within `goal_radius` of the goal (the goal stands right at an object or a bin). Empty if no path.
  std::vector<std::pair<double, double>> static_path(
    const Pose2D & from, const Pose2D & to, double inflation = 0.158, double goal_radius = 0.30) const;

  // walls 100, seen floor 0, not seen -1
  nav_msgs::msg::OccupancyGrid to_msg() const;
  size_t seen_cells() const;

private:
  bool cell(double x, double y, int & cx, int & cy) const;
  std::pair<double, double> unseen_around(int cx, int cy) const;
  bool fits(double x, double y, double yaw) const;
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
  void add_view(const geometry_msgs::msg::TransformStamped & map_from_camera);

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
