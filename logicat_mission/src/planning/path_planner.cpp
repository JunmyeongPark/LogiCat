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
  config_.approach_max = node_.declare_parameter("path_planner.approach_max", config_.approach_max);
  config_.footprint_skip_start =
    node_.declare_parameter("path_planner.footprint_skip_start", config_.footprint_skip_start);
  config_.astar.start_escape = node_.declare_parameter("path_planner.start_escape", config_.astar.start_escape);
  config_.astar.smooth = node_.declare_parameter("path_planner.smooth", config_.astar.smooth);
  config_.astar.prefer_clearance =
    node_.declare_parameter("path_planner.prefer_clearance", config_.astar.prefer_clearance);
  config_.astar.clearance_weight =
    node_.declare_parameter("path_planner.clearance_weight", config_.astar.clearance_weight);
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
  // approach phase: the straight segment starts where the robot can turn on the spot (approach_max), so it drives in
  // straight and backs out the same way (reverse_to_rotate_free) before any turn near the target
  const double lead = straight_in ?
    approach_lead_for(grid_, goal, config_.approach_lead, config_.approach_max) : 0.0;
  if (straight_in && lead > config_.approach_lead + 1e-6) {
    RCLCPP_INFO(node_.get_logger(), "approach: straight in over the last %.2f m (from a pose where it can turn)", lead);
  }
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
std::optional<size_t> PathPlanner::blocked_pose(const std::vector<Pose2D> & poses, size_t straight_from,
  size_t & first) const
{
  first = 0;
  while (first + 1 < poses.size() &&
    std::hypot(poses[first].x - poses.front().x, poses[first].y - poses.front().y) < config_.footprint_skip_start)
  {
    ++first;
  }
  // keepout: a path that starts inside it may leave it; once out, it must not enter it again before the straight part
  const auto inside = [this](const Pose2D & q) {
      return keepout_ && keepout_r_ > 0.0 && std::hypot(q.x - keepout_->first, q.y - keepout_->second) < keepout_r_;
    };
  bool leaving = !poses.empty() && inside(poses.front());
  for (size_t i = first; i < poses.size(); ++i) {
    const auto & q = poses[i];
    bool ok = i >= straight_from ?
      grid_.footprint_clear(q, fp_back_, fp_front_, fp_half_, 0.0, true) : grid_.drive_free(q.x, q.y);
    if (ok && i < straight_from) {
      if (!inside(q)) {
        leaving = false;
      } else if (!leaving) {
        ok = false;   // crosses the target's drive padding on the way to its approach line
      }
    }
    if (!ok) {
      return i;
    }
  }
  return std::nullopt;
}

void PathPlanner::start_best(uint64_t request_id, const std::vector<Pose2D> & goals, bool straight_in)
{
  if (goals.size() < 2 || !config_.check_footprint) {
    start(request_id, goals.empty() ? Pose2D{} : goals.front(), straight_in);
    return;
  }
  const auto robot = robot_.pose();
  if (!robot) {
    start(request_id, goals.front(), straight_in);   // reports "no robot pose"
    return;
  }
  // Each candidate: plan, check, and score by the smallest clearance to walls, partitions and other recorded objects
  // (the obstacle grid: map, LiDAR and camera layers) along the path up to the straight approach (that end stands at
  // the target on purpose). The highest score wins; ties keep the earlier one (nearer the long axis).
  double best_score = -1.0;
  size_t best = goals.size();
  std::vector<Pose2D> best_poses;
  size_t best_straight = 0;
  std::string summary;
  for (size_t k = 0; k < goals.size(); ++k) {
    const Pose2D & goal = goals[k];
    const double off = std::remainder(goal.yaw - goals.front().yaw, 2.0 * M_PI) * 180.0 / M_PI;
    char buf[64];
    const double lead = straight_in ?
      approach_lead_for(grid_, goal, config_.approach_lead, config_.approach_max) : 0.0;
    const Pose2D pre{goal.x - lead * std::cos(goal.yaw), goal.y - lead * std::sin(goal.yaw), goal.yaw};
    auto r = plan_astar(grid_, *robot, pre, config_.astar);
    if (!r.found) {
      std::snprintf(buf, sizeof(buf), " %+.0f: no path;", off);
      summary += buf;
      continue;
    }
    auto poses = std::move(r.poses);
    const size_t straight_from = lead > 0.0 ? poses.size() - 1 : poses.size();
    if (lead > 0.0) {
      const int n = std::max(1, static_cast<int>(std::ceil(lead / 0.03)));
      for (int i = 1; i <= n; ++i) {
        const double back = lead * (1.0 - static_cast<double>(i) / n);
        poses.push_back(Pose2D{goal.x - back * std::cos(goal.yaw), goal.y - back * std::sin(goal.yaw), goal.yaw});
      }
    }
    size_t first = 0;
    if (const auto b = blocked_pose(poses, straight_from, first)) {
      std::snprintf(buf, sizeof(buf), " %+.0f: blocked at pose %zu;", off, *b);
      summary += buf;
      continue;
    }
    const auto min_clearance = [&](size_t from, size_t to) {
        double m = std::numeric_limits<double>::max();
        for (size_t i = from; i < std::min(to, poses.size()); ++i) {
          int cx = 0;
          int cy = 0;
          if (grid_.to_cell(poses[i].x, poses[i].y, cx, cy)) {
            m = std::min(m, grid_.clearance_cell(cx, cy));
          }
        }
        return m;
      };
    double score = min_clearance(first, straight_from);
    if (score > 1e3) {
      // Nothing to score before the straight approach (the robot already stands at its start, 2026-12-13 sim seed 1
      // took such a candidate with an infinite score): score the straight approach itself.
      score = min_clearance(first, poses.size());
    }
    if (score > 1e3) {
      score = 0.0;
    }
    std::snprintf(buf, sizeof(buf), " %+.0f: %.3f m;", off, score);
    summary += buf;
    if (score > best_score + 1e-9) {
      best_score = score;
      best = k;
      best_poses = std::move(poses);
      best_straight = straight_from;
    }
  }
  if (best == goals.size()) {
    RCLCPP_INFO(node_.get_logger(), "approach candidates (deg: clearance):%s none fits", summary.c_str());
    start(request_id, goals.front(), straight_in);   // reports why the main one fails, as before
    return;
  }
  request_id_ = request_id;
  running_ = true;
  collision_along_.reset();
  set_path(best_poses);
  straight_from_ = std::min(best_straight, poses_.size());
  RCLCPP_INFO(node_.get_logger(), "approach candidates (deg: clearance):%s took %+.0f deg (%.3f m), %zu poses, %.2f m",
    summary.c_str(), std::remainder(goals[best].yaw - goals.front().yaw, 2.0 * M_PI) * 180.0 / M_PI, best_score,
    poses_.size(), path_length());
  report(request_id, true, true, plan_error::kNone, "");
}

void PathPlanner::check(uint64_t request_id)
{
  size_t first = 0;
  const std::optional<size_t> blocked = blocked_pose(poses_, straight_from_, first);
  if (!blocked) {
    report(request_id, true, true, plan_error::kNone, "");
    return;
  }
  double along = 0.0;
  for (size_t k = 1; k <= *blocked && k < poses_.size(); ++k) {
    along += std::hypot(poses_[k].x - poses_[k - 1].x, poses_[k].y - poses_[k - 1].y);
  }
  collision_along_ = along;
  {
    const auto & q = poses_[*blocked];
    int cx = 0;
    int cy = 0;
    const double clear = grid_.to_cell(q.x, q.y, cx, cy) ? grid_.clearance_cell(cx, cy) : -1.0;
    const bool straight = *blocked >= straight_from_;
    RCLCPP_INFO(node_.get_logger(),
      "path check: pose %zu/%zu at (%.2f, %.2f) blocked, %.2f m along (%.2f m from the start, checked from pose %zu), "
      "clearance %.3f m, %s", *blocked, poses_.size(), q.x, q.y, along,
      std::hypot(q.x - poses_.front().x, q.y - poses_.front().y), first, clear,
      straight ? "straight approach (footprint on obstacle cells)" : "drive padding");
  }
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
