// path_planner: forward path (Nav2 ComputePathToPose + footprint check of the whole path with planner_server's
// IsPathValid). docs 4.2, names in 4.7. RETREAT does not plan (path_tracker uses BackUp).
// Result: Event PlanResult (path_found, footprint_ok, nav2_error), or Error.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "logicat_mission/planning/action_call.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav2_msgs/srv/is_path_valid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

// Names read from parameters path_planner.* (config/mission.yaml). Agreed with nav2.yaml, docs 4.7.
struct PathPlannerConfig
{
  std::string compute_path_action{"/compute_path_to_pose"};
  std::string planner_id{"GridBased"};
  std::string is_path_valid_service{"/is_path_valid"};  // footprint check of the whole path
  bool check_footprint{true};
  double approach_lead{0.12};   // object / bin goals: plan to this far before the goal, then a straight segment
  double footprint_skip_start{0.10};  // footprint check from this far along the path (the robot stands at the start)
};

class PathPlanner
{
public:
  PathPlanner(rclcpp::Node & node, EventSink sink, const std::string & map_frame);

  // Plan from the current pose to `goal` (map frame). The result comes back through the sink.
  // `straight_in`: object and bin goals stand right at the target, inside its inflation where the planner finds
  // no path. Plan to approach_lead before the goal and append a straight segment to it (driven in APPROACH mode);
  // the footprint check covers the whole path.
  void start(uint64_t request_id, const Pose2D & goal, bool straight_in = false);
  // Footprint check of a given path (map frame, e.g. turn_clearance.hpp straight_approach) in place of a planned
  // one; the result comes back through the sink like start()'s.
  void check_path(uint64_t request_id, const std::vector<Pose2D> & poses);
  void cancel();
  const nav_msgs::msg::Path & path() const {return path_;}
  double path_length() const;
  const PathPlannerConfig & config() const {return config_;}
  // Last plan whose footprint check failed: how far along the path (from its start) the first colliding pose lies;
  // nothing for any other result. A collision within the first turn means no room to turn where the robot stands.
  std::optional<double> collision_along() const {return collision_along_;}

private:
  using Compute = nav2_msgs::action::ComputePathToPose;
  using IsPathValid = nav2_msgs::srv::IsPathValid;
  void check_footprint(uint64_t request_id);
  void report(uint64_t request_id, bool found, bool footprint_ok, uint16_t nav2_error, const std::string & detail);
  void error(uint64_t request_id, const std::string & detail);

  rclcpp::Node & node_;
  EventSink sink_;
  std::string map_frame_;
  PathPlannerConfig config_;
  ActionCall<Compute> compute_;
  rclcpp::Client<IsPathValid>::SharedPtr valid_client_;
  uint64_t request_id_{0};
  bool running_{false};
  nav_msgs::msg::Path path_;
  std::optional<double> collision_along_;
};

}  // namespace logicat_mission
