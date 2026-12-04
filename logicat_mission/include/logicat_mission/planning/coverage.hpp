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

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

struct CoverageParams
{
  double half_fov{0.6};          // rad, horizontal half field of view used for coverage (D435 colour ~69 deg)
  double range_min{0.15};        // m from the camera: closer floor is not in the image
  double range_max{0.9};         // m: farther floor is seen but objects are not detected reliably
  double self_radius{0.25};      // m around the camera: the robot stands there, nothing to find (not in view)
  int free_below{50};            // map value [0, free_below): free floor
  int occupied_from{65};         // map value >= occupied_from: wall / box (Nav2 lethal threshold)
  double min_frontier{0.35};     // m of frontier length (robot width 0.32 m), as explore.yaml
  double gain{1.0};              // weight of frontier length in the cost
  double standoff{0.35};         // m: stand this far before the frontier, facing it
  double skip_radius{0.3};       // m: frontiers near an unreachable goal are not offered again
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
  // Next frontier goal (stand-off pose facing the frontier), or nothing.
  std::optional<Pose2D> next_frontier(const Pose2D & robot) const;
  void skip(const Pose2D & goal) {skipped_.push_back(goal);}

  // walls 100, seen floor 0, not seen -1
  nav_msgs::msg::OccupancyGrid to_msg() const;
  size_t seen_cells() const;

private:
  bool cell(double x, double y, int & cx, int & cy) const;
  std::pair<double, double> unseen_around(int cx, int cy) const;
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
  CoverageMap(rclcpp::Node & node, const std::string & map_frame);

  // Called by search for every scan step with a valid floor plane.
  void add_view(const geometry_msgs::msg::TransformStamped & map_from_camera);

  std::optional<Pose2D> next_frontier(const Pose2D & robot) const override {return grid_.next_frontier(robot);}
  void skip(const Pose2D & goal) override;

private:
  rclcpp::Node & node_;
  std::string map_frame_;
  CoverageGrid grid_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr coverage_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

}  // namespace logicat_mission
