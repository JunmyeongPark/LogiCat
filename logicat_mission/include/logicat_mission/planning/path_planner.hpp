// path_planner: forward path with 8-direction A* on the drive grid (obstacle_grid.hpp, plan 5-3), and the check of a
// path against the drive grid (replaces Nav2 ComputePathToPose and IsPathValid). RETREAT does not plan.
// Result: Event PlanResult (path_found, footprint_ok, nav2_error = astar.hpp plan_error), or Error.
// The planning runs in the master tick (A* on a 2-3 cm grid takes milliseconds); the result goes through the sink
// and is handled in the next tick like every module result.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "logicat_mission/planning/astar.hpp"
#include "logicat_mission/planning/obstacle_grid.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

struct PathPlannerConfig
{
  bool check_footprint{true};
  double approach_lead{0.12};   // object / bin goals: plan to this far before the goal, then a straight segment
  // Approach phase: the straight segment may start up to this far back, where the robot can turn on the spot
  // (approach_lead_for). <= approach_lead: always approach_lead (as before).
  double approach_max{0.0};
  double footprint_skip_start{0.10};  // check from this far along the path (the robot stands at the start)
  AStarParams astar;
};

class PathPlanner
{
public:
  PathPlanner(rclcpp::Node & node, EventSink sink, RobotState & robot, const ObstacleGrid & grid);

  // Plan from the current pose to `goal` (map frame). The result comes back through the sink.
  // `straight_in`: object and bin goals stand right at the target. Plan to approach_lead before the goal and append a
  // straight segment to it (driven in APPROACH mode); the check covers the whole path.
  void start(uint64_t request_id, const Pose2D & goal, bool straight_in = false);
  // Several goals (TargetPlanner::goal_candidates, user 2026-12-12): plan and check each, take the one whose path
  // keeps farthest from obstacles (smallest clearance along it, the straight approach end left out). None fits: as
  // start() with the first.
  void start_best(uint64_t request_id, const std::vector<Pose2D> & goals, bool straight_in = false);
  // Check of a given path (map frame, e.g. turn_clearance.hpp straight_approach) in place of a planned one.
  void check_path(uint64_t request_id, const std::vector<Pose2D> & poses);
  void cancel() {running_ = false;}
  const nav_msgs::msg::Path & path() const {return path_;}
  // Index of the pose where the straight approach starts (== path size: none).
  size_t straight_from() const {return straight_from_;}
  double path_length() const;
  const PathPlannerConfig & config() const {return config_;}
  // Body rectangle about base_link (coverage.footprint_*), for the straight approach part of a path.
  void set_footprint(double back, double front, double half_width) {fp_back_ = back; fp_front_ = front; fp_half_ = half_width;}
  // Last plan whose check failed: how far along the path (from its start) the first blocked pose lies.
  std::optional<double> collision_along() const {return collision_along_;}
  // The approach target, left out of the grid: the path before its straight approach must keep this far from it
  // (its drive padding), so the way to the far end of a lying object's axis goes round it (user 2026-12-13 18:2x).
  void set_keepout(std::optional<std::pair<double, double>> xy, double radius) {keepout_ = xy; keepout_r_ = radius;}

private:
  void set_path(const std::vector<Pose2D> & poses);
  void check(uint64_t request_id);
  std::optional<size_t> blocked_pose(const std::vector<Pose2D> & poses, size_t straight_from, size_t & first) const;
  void report(uint64_t request_id, bool found, bool footprint_ok, uint16_t error, const std::string & detail);

  rclcpp::Node & node_;
  EventSink sink_;
  RobotState & robot_;
  const ObstacleGrid & grid_;
  PathPlannerConfig config_;
  uint64_t request_id_{0};
  bool running_{false};
  nav_msgs::msg::Path path_;
  std::vector<Pose2D> poses_;
  size_t straight_from_{0};   // poses from here on: the straight approach, checked with the footprint
  double fp_back_{0.21};
  double fp_front_{0.10};
  double fp_half_{0.158};
  std::optional<double> collision_along_;
  std::optional<std::pair<double, double>> keepout_;
  double keepout_r_{0.0};
};

}  // namespace logicat_mission
