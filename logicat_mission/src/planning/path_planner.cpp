#include "logicat_mission/planning/path_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace logicat_mission
{

PathPlanner::PathPlanner(rclcpp::Node & node, EventSink sink, RobotState & robot, const ObstacleGrid & grid)
: node_(node), sink_(std::move(sink)), robot_(robot), grid_(grid)
{
  config_.check_footprint = node_.declare_parameter("path_planner.check_footprint", config_.check_footprint);
  config_.approach_lead = node_.declare_parameter("path_planner.approach_lead", config_.approach_lead);
  config_.footprint_skip_start =
    node_.declare_parameter("path_planner.footprint_skip_start", config_.footprint_skip_start);
  config_.astar.start_escape = node_.declare_parameter("path_planner.start_escape", config_.astar.start_escape);
}

void PathPlanner::start(uint64_t request_id, const Pose2D & goal, bool straight_in)
{
  request_id_ = request_id;
  running_ = true;
  path_ = nav_msgs::msg::Path();
  poses_.clear();
  straight_from_ = 0;
  collision_along_.reset();
  const auto robot = robot_.pose();
  if (!robot) {
    report(request_id, false, true, plan_error::kStartOutsideMap, "no robot pose");
    return;
  }
  const double lead = straight_in ? config_.approach_lead : 0.0;
  const Pose2D pre{goal.x - lead * std::cos(goal.yaw), goal.y - lead * std::sin(goal.yaw), goal.yaw};
  const auto t0 = std::chrono::steady_clock::now();
  auto r = plan_astar(grid_, *robot, pre, config_.astar);
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  if (!r.found) {
    RCLCPP_INFO(node_.get_logger(), "A*: no path to (%.2f, %.2f): %s (%.1f ms)", pre.x, pre.y, r.detail.c_str(), ms);
    report(request_id, false, true, r.error, r.detail);
    return;
  }
  auto poses = std::move(r.poses);
  const size_t straight_from = lead > 0.0 ? poses.size() - 1 : std::numeric_limits<size_t>::max();
  if (lead > 0.0) {  // straight in: one pose every 3 cm, facing the goal
    const int n = std::max(1, static_cast<int>(std::ceil(lead / 0.03)));
    for (int i = 1; i <= n; ++i) {
      const double back = lead * (1.0 - static_cast<double>(i) / n);
      poses.push_back(Pose2D{goal.x - back * std::cos(goal.yaw), goal.y - back * std::sin(goal.yaw), goal.yaw});
    }
  }
  set_path(poses);
  straight_from_ = std::min(straight_from, poses_.size());
  RCLCPP_INFO(node_.get_logger(), "A*: %zu poses, %.2f m (%.1f ms)", poses_.size(), path_length(), ms);
  if (config_.check_footprint) {
    check(request_id);
  } else {
    report(request_id, true, true, plan_error::kNone, "");
  }
}

void PathPlanner::check_path(uint64_t request_id, const std::vector<Pose2D> & poses)
{
  request_id_ = request_id;
  running_ = true;
  collision_along_.reset();
  set_path(poses);
  // A given straight approach (turn_clearance straight_approach) ends at the target: its last approach_lead with the
  // footprint, the rest with the drive padding.
  straight_from_ = poses_.size();
  double back = 0.0;
  while (straight_from_ > 0) {
    const auto & a = poses_[straight_from_ - 1];
    const auto & b = poses_.back();
    back = std::hypot(b.x - a.x, b.y - a.y);
    if (back > config_.approach_lead + 1e-6) {
      break;
    }
    --straight_from_;
  }
  if (poses_.empty()) {
    report(request_id, false, true, plan_error::kNone, "empty path");
  } else if (config_.check_footprint) {
    check(request_id);
  } else {
    report(request_id, true, true, plan_error::kNone, "");
  }
}

void PathPlanner::set_path(const std::vector<Pose2D> & poses)
{
  poses_ = poses;
  path_ = nav_msgs::msg::Path();
  path_.header.frame_id = robot_.map_frame();
  path_.header.stamp = node_.now();
  for (const auto & q : poses_) {
    geometry_msgs::msg::PoseStamped p;
    p.header = path_.header;
    p.pose.position.x = q.x;
    p.pose.position.y = q.y;
    p.pose.orientation = quaternion_from_yaw(q.yaw);
    path_.poses.push_back(p);
  }
}

// Every pose from footprint_skip_start on must lie on a drive-free cell (the drive padding replaces the footprint),
// except the straight approach to an object or a bin: it stands right at the target on purpose, so there the
// footprint must not cover an obstacle cell (no padding), as Nav2's IsPathValid with max_cost 254 did.
void PathPlanner::check(uint64_t request_id)
{
  size_t first = 0;
  while (first + 1 < poses_.size() &&
    std::hypot(poses_[first].x - poses_.front().x, poses_[first].y - poses_.front().y) <
    config_.footprint_skip_start)
  {
    ++first;
  }
  std::optional<size_t> blocked;
  for (size_t i = first; i < poses_.size() && !blocked; ++i) {
    const auto & q = poses_[i];
    const bool ok = i >= straight_from_ ?
      grid_.footprint_clear(q, fp_back_, fp_front_, fp_half_, 0.0, true) : grid_.drive_free(q.x, q.y);
    if (!ok) {
      blocked = i;
    }
  }
  if (!blocked) {
    report(request_id, true, true, plan_error::kNone, "");
    return;
  }
  double along = 0.0;
  for (size_t k = 1; k <= *blocked && k < poses_.size(); ++k) {
    along += std::hypot(poses_[k].x - poses_[k - 1].x, poses_[k].y - poses_[k - 1].y);
  }
  collision_along_ = along;
  report(request_id, true, false, plan_error::kNone, "pose " + std::to_string(*blocked) + " inside the drive padding");
}

void PathPlanner::report(uint64_t request_id, bool found, bool footprint_ok, uint16_t error,
  const std::string & detail)
{
  if (!running_ || request_id != request_id_) {
    return;
  }
  running_ = false;
  Event e;
  e.type = EventType::PlanResult;
  e.module = Module::Plan;
  e.request_id = request_id;
  e.path_found = found;
  e.footprint_ok = footprint_ok;
  e.nav2_error = error;
  e.detail = detail;
  sink_(e);
}

double PathPlanner::path_length() const
{
  return logicat_mission::path_length(poses_);
}

}  // namespace logicat_mission
