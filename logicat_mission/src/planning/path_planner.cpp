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
  config_.check_start_turn = node_.declare_parameter("path_planner.start_turn.check", config_.check_start_turn);
  config_.start_turn_objects =
    node_.declare_parameter("path_planner.start_turn.objects", config_.start_turn_objects);
  config_.start_turn_lookahead =
    node_.declare_parameter("path_planner.start_turn.lookahead", config_.start_turn_lookahead);
  config_.start_turn_min = node_.declare_parameter("path_planner.start_turn.min_deg",
    config_.start_turn_min * 180.0 / M_PI) * M_PI / 180.0;
}

void PathPlanner::start(uint64_t request_id, const Pose2D & goal, bool straight_in)
{
  request_id_ = request_id;
  running_ = true;
  path_ = nav_msgs::msg::Path();
  poses_.clear();
  straight_from_ = 0;
  collision_along_.reset();
  pre_spin_ = 0.0;
  start_turn_blocked_ = false;
  start_turn_hits_object_ = false;
  const auto robot = robot_.pose();
  start_pose_ = robot;
  if (!robot) {
    report(request_id, false, true, plan_error::kStartOutsideMap, "no robot pose");
    return;
  }
  const double lead = straight_in ? config_.approach_lead : 0.0;
  const Pose2D pre{goal.x - lead * std::cos(goal.yaw), goal.y - lead * std::sin(goal.yaw), goal.yaw};
  plan_goal_ = pre;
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
  pre_spin_ = 0.0;
  start_turn_blocked_ = false;
  start_turn_hits_object_ = false;
  start_pose_ = robot_.pose();
  plan_goal_.reset();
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
  pre_spin_ = 0.0;
  start_turn_blocked_ = false;
  start_turn_hits_object_ = false;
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
    if (!start_turn_ok()) {
      collision_along_ = 0.0;
      report(request_id, true, false, plan_error::kNone, "the start turn sweeps a wall or a box either way");
      return;
    }
    report(request_id, true, true, plan_error::kNone, "");
    return;
  }
  double along = 0.0;
  for (size_t k = 1; k <= *blocked && k < poses_.size(); ++k) {
    along += std::hypot(poses_[k].x - poses_[k - 1].x, poses_[k].y - poses_[k - 1].y);
  }
  collision_along_ = along;
  const bool straight = *blocked >= straight_from_;
  RCLCPP_INFO(node_.get_logger(), "path check: pose %zu of %zu (%.2f m along, at %.2f, %.2f) %s", *blocked,
    poses_.size(), along, poses_[*blocked].x, poses_[*blocked].y,
    straight ? "footprint on an obstacle (straight approach)" : "inside the drive padding");
  report(request_id, true, false, plan_error::kNone, "pose " + std::to_string(*blocked) + " inside the drive padding");
}

// The robot turns on the spot toward the path first (control: toward its carrot, the shorter way, in place beyond
// 45 deg and on a tight arc below). The path check above starts footprint_skip_start along the path and the drive
// padding is a circle smaller than the swept corners (0.263 m), so a box beside the robot was swept (2026-12-10).
bool PathPlanner::start_turn_ok()
{
  pre_spin_ = 0.0;
  start_turn_blocked_ = false;
  start_turn_hits_object_ = false;
  if (!config_.check_start_turn || !start_pose_ || poses_.empty() || !grid_.has_map()) {
    return true;
  }
  const Pose2D & r = *start_pose_;
  const Pose2D * aim = &poses_.back();
  for (const auto & q : poses_) {
    if (std::hypot(q.x - r.x, q.y - r.y) >= config_.start_turn_lookahead) {
      aim = &q;
      break;
    }
  }
  if (std::hypot(aim->x - r.x, aim->y - r.y) < 0.03) {
    return true;   // nothing to turn to
  }
  const double to = std::atan2(aim->y - r.y, aim->x - r.x);
  const double d = std::remainder(to - r.yaw, 2.0 * M_PI);
  if (std::abs(d) < config_.start_turn_min) {
    return true;
  }
  double margin = node_.has_parameter("coverage.clear_margin") ?
    node_.get_parameter("coverage.clear_margin").as_double() : 0.01;
  if (!grid_.footprint_clear(r, fp_back_, fp_front_, fp_half_, margin)) {
    margin = 0.0;   // already within the margin where it stands (it drove right up to something)
    if (!grid_.footprint_clear(r, fp_back_, fp_front_, fp_half_, 0.0)) {
      RCLCPP_WARN(node_.get_logger(), "start turn: the footprint already covers a wall or a box, not checked");
      return true;
    }
  }
  // Recorded floor objects (camera layer, the target of an object goal included until it is tracked): not where the
  // footprint already covers one where it stands (it stands right at it, e.g. to pick it).
  const bool objects = config_.start_turn_objects &&
    !grid_.footprint_on_object(r, fp_back_, fp_front_, fp_half_, 0.0);
  const auto sweeps_object = [&](int side) {
      return objects && grid_.turn_sweeps_object(r, to, side, fp_back_, fp_front_, fp_half_, 0.0);
    };
  const int shorter = d >= 0.0 ? 1 : -1;
  const double other_way = d >= 0.0 ? d - 2.0 * M_PI : d + 2.0 * M_PI;
  const bool object_short = sweeps_object(shorter);
  if (!object_short && grid_.turn_clear(r, to, shorter, fp_back_, fp_front_, fp_half_, margin)) {
    return true;
  }
  const bool object_other = sweeps_object(-shorter);
  if (!object_other && grid_.turn_clear(r, to, -shorter, fp_back_, fp_front_, fp_half_, margin)) {
    pre_spin_ = other_way;
    RCLCPP_WARN(node_.get_logger(), "start turn: %.0f deg %s sweeps %s (margin %.2f m), turn %.0f deg the other way "
      "first", std::abs(d) * 180.0 / M_PI, shorter > 0 ? "left" : "right",
      object_short ? "a recorded object" : "a wall or a box", margin, std::abs(pre_spin_) * 180.0 / M_PI);
    return true;
  }
  start_turn_blocked_ = true;
  if (object_short && !object_other) {
    pre_spin_ = other_way;   // if it plans anyway: off the object, along the wall
  }
  start_turn_hits_object_ = object_short && object_other;
  RCLCPP_WARN(node_.get_logger(), "start turn: %.0f deg sweeps %s either way (margin %.2f m)%s",
    std::abs(d) * 180.0 / M_PI, start_turn_hits_object_ ? "a recorded object" : "a wall, a box or an object", margin,
    pre_spin_ != 0.0 ? ", the other way only walls" : "");
  return false;
}

double PathPlanner::straight_tail() const
{
  double len = 0.0;
  for (size_t i = straight_from_ + 1; i < poses_.size(); ++i) {
    len += std::hypot(poses_[i].x - poses_[i - 1].x, poses_[i].y - poses_[i - 1].y);
  }
  return len;
}

bool PathPlanner::blocked_only_by_lidar() const
{
  const auto r = robot_.pose();
  if (!plan_goal_ || !r || start_turn_blocked_) {
    return false;
  }
  AStarParams p = config_.astar;
  return open_without_lidar(grid_, *r, *plan_goal_, config_.footprint_skip_start, p);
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
