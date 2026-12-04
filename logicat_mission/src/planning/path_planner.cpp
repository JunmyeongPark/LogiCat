#include "logicat_mission/planning/path_planner.hpp"

#include <cmath>

#include "logicat_mission/planning/robot_state.hpp"

namespace logicat_mission
{

namespace
{
PathPlannerConfig read_config(rclcpp::Node & node)
{
  PathPlannerConfig c;
  c.compute_path_action = node.declare_parameter("path_planner.compute_path_action", c.compute_path_action);
  c.planner_id = node.declare_parameter("path_planner.planner_id", c.planner_id);
  c.is_path_valid_service = node.declare_parameter("path_planner.is_path_valid_service", c.is_path_valid_service);
  c.check_footprint = node.declare_parameter("path_planner.check_footprint", c.check_footprint);
  return c;
}
}  // namespace

PathPlanner::PathPlanner(rclcpp::Node & node, EventSink sink, const std::string & map_frame)
: node_(node), sink_(std::move(sink)), map_frame_(map_frame), config_(read_config(node)),
  compute_(node, config_.compute_path_action)
{
  valid_client_ = node_.create_client<IsPathValid>(config_.is_path_valid_service);
}

void PathPlanner::start(uint64_t request_id, const Pose2D & goal)
{
  request_id_ = request_id;
  running_ = true;
  path_ = nav_msgs::msg::Path();

  Compute::Goal g;
  g.goal.header.frame_id = map_frame_;
  g.goal.header.stamp = node_.now();
  g.goal.pose.position.x = goal.x;
  g.goal.pose.position.y = goal.y;
  g.goal.pose.orientation = quaternion_from_yaw(goal.yaw);
  g.planner_id = config_.planner_id;
  g.use_start = false;
  compute_.send(
    g,
    [this, request_id](const ActionCall<Compute>::Result & r) {
      if (!r.result) {
        error(request_id, "planner returned no result");
        return;
      }
      if (r.code != rclcpp_action::ResultCode::SUCCEEDED || r.result->path.poses.empty()) {
        report(request_id, false, true, r.result->error_code, r.result->error_msg);
        return;
      }
      path_ = r.result->path;
      if (config_.check_footprint) {
        check_footprint(request_id);
      } else {
        report(request_id, true, true, 0, "");
      }
    },
    [this, request_id](const std::string & why) {error(request_id, why);});
}

// NavFn plans a point robot; check every pose of the path with the robot footprint (docs 4.2).
void PathPlanner::check_footprint(uint64_t request_id)
{
  if (!valid_client_->service_is_ready()) {
    error(request_id, "service " + config_.is_path_valid_service + " not available");
    return;
  }
  auto req = std::make_shared<IsPathValid::Request>();
  req->path = path_;
  req->max_cost = 254;          // a lethal cell under the footprint; inscribed/inflated cells are not contact
  req->consider_unknown_as_obstacle = false;
  req->footprint = "";          // the costmap's own footprint
  req->stop_at_first_collision = true;
  valid_client_->async_send_request(
    req, [this, request_id](rclcpp::Client<IsPathValid>::SharedFuture f) {
      const auto res = f.get();
      if (!res || !res->success) {
        error(request_id, "is_path_valid failed");
        return;
      }
      report(request_id, true, res->is_valid, 0,
        res->is_valid ? "" : "footprint collides at pose " +
        (res->invalid_pose_indices.empty() ? std::string("?") : std::to_string(res->invalid_pose_indices.front())));
    });
}

void PathPlanner::report(
  uint64_t request_id, bool found, bool footprint_ok, uint16_t nav2_error, const std::string & detail)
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
  e.nav2_error = nav2_error;
  e.detail = detail;
  sink_(e);
}

void PathPlanner::error(uint64_t request_id, const std::string & detail)
{
  if (!running_ || request_id != request_id_) {
    return;
  }
  running_ = false;
  Event e;
  e.type = EventType::Error;
  e.module = Module::Plan;
  e.request_id = request_id;
  e.detail = detail;
  sink_(e);
}

void PathPlanner::cancel()
{
  running_ = false;
  compute_.cancel();
}

double PathPlanner::path_length() const
{
  double len = 0.0;
  for (size_t i = 1; i < path_.poses.size(); ++i) {
    const auto & a = path_.poses[i - 1].pose.position;
    const auto & b = path_.poses[i].pose.position;
    len += std::hypot(b.x - a.x, b.y - a.y);
  }
  return len;
}

}  // namespace logicat_mission
