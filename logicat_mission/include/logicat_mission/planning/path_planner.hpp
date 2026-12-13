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
  double footprint_skip_start{0.10};  // check from this far along the path (the robot stands at the start)
  // The turn on the spot at the start (control turns toward its carrot, the shorter way): checked on map and LiDAR
  // cells with the footprint plus coverage.clear_margin (real robot 2026-12-10: it swept a box beside the robot).
  // Blocked the shorter way but clear the other way: the tracker turns the other way first (pre_spin). Blocked both
  // ways: footprint_ok false with collision_along 0, so planning_master makes room on the map first (straight move,
  // back out the way it came in); when none does, it plans anyway. With start_turn_objects the turn must not sweep a
  // recorded floor object either (fake world 2026-12-11, p3_random seed 1: a plan-anyway turn pushed a bottle): when
  // only one way sweeps one, the plan-anyway turn goes the other way; when both do, start_turn_hits_object() and
  // planning_master skips a frontier or viewpoint goal instead of planning anyway.
  bool check_start_turn{true};
  bool start_turn_objects{true};
  double start_turn_lookahead{0.12};  // m along the path: where the robot turns to (control's carrot, L_d 0.12)
  double start_turn_min{10.0 * 3.14159265358979323846 / 180.0};  // rad: smaller turns are not checked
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
  // Check of a given path (map frame, e.g. turn_clearance.hpp straight_approach) in place of a planned one.
  void check_path(uint64_t request_id, const std::vector<Pose2D> & poses);
  void cancel() {running_ = false;}
  const nav_msgs::msg::Path & path() const {return path_;}
  double path_length() const;
  const PathPlannerConfig & config() const {return config_;}
  // Body rectangle about base_link (coverage.footprint_*), for the straight approach part of a path.
  void set_footprint(double back, double front, double half_width) {fp_back_ = back; fp_front_ = front; fp_half_ = half_width;}
  // Last plan whose check failed: how far along the path (from its start) the first blocked pose lies.
  std::optional<double> collision_along() const {return collision_along_;}
  // Last plan: turn on the spot by this much (rad, signed, the longer way) before following it; 0 = none.
  double pre_spin() const {return pre_spin_;}
  // Last plan was refused because the start turn sweeps a wall or a box either way.
  bool start_turn_blocked() const {return start_turn_blocked_;}
  // ... and either way the turn sweeps a recorded floor object too (start_turn_objects).
  bool start_turn_hits_object() const {return start_turn_hits_object_;}
  // Length of the straight approach at the end of the last path (it stands right at the target), 0 if none.
  double straight_tail() const;
  // The last start() failed (no path, or a pose inside the drive padding) and only cells the LiDAR sees now block it:
  // without them A* finds a drive-free way from where the robot stands (open_without_lidar). A box in the way, soon
  // taken away (2026-12-11 rules). False after check_path() and for a refused start turn.
  bool blocked_only_by_lidar() const;

private:
  void set_path(const std::vector<Pose2D> & poses);
  void check(uint64_t request_id);
  bool start_turn_ok();   // sets pre_spin_ / start_turn_blocked_ / start_turn_hits_object_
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
  std::optional<Pose2D> start_pose_;   // robot pose the last path starts from
  double pre_spin_{0.0};
  bool start_turn_blocked_{false};
  bool start_turn_hits_object_{false};
  std::optional<Pose2D> plan_goal_;   // last start(): the A* goal (approach_lead before the goal); none after check_path
};

}  // namespace logicat_mission
