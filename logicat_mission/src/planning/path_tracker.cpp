#include "logicat_mission/planning/path_tracker.hpp"

#include <cmath>
#include <limits>

namespace logicat_mission
{

namespace
{
DriveModeIds declare_mode(rclcpp::Node & node, const std::string & mode, const DriveModeIds & def)
{
  const std::string p = "path_tracker." + mode + ".";
  return {
    node.declare_parameter(p + "controller_id", def.controller_id),
    node.declare_parameter(p + "goal_checker_id", def.goal_checker_id),
    node.declare_parameter(p + "progress_checker_id", def.progress_checker_id)};
}

PathTrackerConfig read_config(rclcpp::Node & node)
{
  PathTrackerConfig c;
  c.follow_path_action = node.declare_parameter("path_tracker.follow_path_action", c.follow_path_action);
  c.backup_action = node.declare_parameter("path_tracker.backup_action", c.backup_action);
  c.spin_action = node.declare_parameter("path_tracker.spin_action", c.spin_action);
  c.drive_on_heading_action = node.declare_parameter("path_tracker.drive_on_heading_action", c.drive_on_heading_action);
  c.normal = declare_mode(node, "normal", c.normal);
  c.approach = declare_mode(node, "approach", c.approach);
  c.reverse = declare_mode(node, "reverse", c.reverse);
  c.approach_distance = node.declare_parameter("path_tracker.approach_distance", c.approach_distance);
  c.retreat_distance = node.declare_parameter("path_tracker.retreat_distance", c.retreat_distance);
  c.retreat_speed = node.declare_parameter("path_tracker.retreat_speed", c.retreat_speed);
  c.unstick_angle = node.declare_parameter("path_tracker.unstick_angle", c.unstick_angle);
  c.clear_speed = node.declare_parameter("path_tracker.clear_speed", c.clear_speed);
  c.command_topic = node.declare_parameter("path_tracker.stuck.command_topic", c.command_topic);
  c.output_topic = node.declare_parameter("path_tracker.stuck.output_topic", c.output_topic);
  c.stamped = node.declare_parameter("path_tracker.stuck.stamped", c.stamped);
  c.stuck_time = node.declare_parameter("path_tracker.stuck.time", c.stuck_time);
  // Same service as the planner's footprint check (declared by path_planner, which is created first).
  if (node.has_parameter("path_planner.is_path_valid_service")) {
    c.is_path_valid_service = node.get_parameter("path_planner.is_path_valid_service").as_string();
  }
  c.recheck_period = node.declare_parameter("path_tracker.recheck.period", c.recheck_period);
  c.recheck_confirm = static_cast<int>(node.declare_parameter("path_tracker.recheck.confirm",
    static_cast<int64_t>(c.recheck_confirm)));
  c.recheck_lookahead = node.declare_parameter("path_tracker.recheck.lookahead", c.recheck_lookahead);
  return c;
}

bool moving(double v, double w) {return std::fabs(v) > 0.005 || std::fabs(w) > 0.02;}
}  // namespace

PathTracker::PathTracker(rclcpp::Node & node, EventSink sink, RobotState & robot)
: node_(node), sink_(std::move(sink)), robot_(robot), config_(read_config(node)),
  follow_(node, config_.follow_path_action), backup_(node, config_.backup_action),
  spin_(node, config_.spin_action), drive_(node, config_.drive_on_heading_action),
  last_command_moving_(0, 0, node.get_clock()->get_clock_type()),
  last_output_moving_(0, 0, node.get_clock()->get_clock_type()),
  stuck_since_(0, 0, node.get_clock()->get_clock_type())
{
  const auto qos = rclcpp::QoS(10);
  if (config_.stamped) {
    using T = geometry_msgs::msg::TwistStamped;
    command_sub_ = node_.create_subscription<T>(config_.command_topic, qos,
        [this](T::ConstSharedPtr m) {on_command(m->twist.linear.x, m->twist.angular.z);});
    output_sub_ = node_.create_subscription<T>(config_.output_topic, qos,
        [this](T::ConstSharedPtr m) {on_output(m->twist.linear.x, m->twist.angular.z);});
  } else {
    using T = geometry_msgs::msg::Twist;
    command_sub_ = node_.create_subscription<T>(config_.command_topic, qos,
        [this](T::ConstSharedPtr m) {on_command(m->linear.x, m->angular.z);});
    output_sub_ = node_.create_subscription<T>(config_.output_topic, qos,
        [this](T::ConstSharedPtr m) {on_output(m->linear.x, m->angular.z);});
  }
  stuck_timer_ = node_.create_wall_timer(std::chrono::milliseconds(100), [this]() {watch_stuck();});
  valid_client_ = node_.create_client<nav2_msgs::srv::IsPathValid>(config_.is_path_valid_service);
  if (config_.recheck_period > 0.0) {
    recheck_timer_ = node_.create_wall_timer(
      std::chrono::duration<double>(config_.recheck_period), [this]() {recheck_path();});
  }
}

// ---- path re-check while driving ---------------------------------------------------------------------------

// Only in NORMAL mode: in APPROACH the goal stands right at an object or a bin, whose cells may touch the
// footprint, and the robot is slow enough for the collision monitor.
void PathTracker::recheck_path()
{
  if (!following_ || mode_ != MissionState::MODE_NORMAL || recheck_pending_ || path_.poses.empty() ||
    !valid_client_->service_is_ready())
  {
    return;
  }
  auto req = std::make_shared<nav2_msgs::srv::IsPathValid::Request>();
  // From 0.10 m ahead of the pose nearest the robot: the poses right at the robot carry the path's heading while
  // the robot may still be turning onto it (the collision monitor covers that).
  req->path = path_;
  if (const auto r = robot_.pose()) {
    size_t near = 0;
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < path_.poses.size(); ++i) {
      const double d = std::hypot(path_.poses[i].pose.position.x - r->x, path_.poses[i].pose.position.y - r->y);
      if (d < best) {
        best = d;
        near = i;
      }
    }
    size_t first = near;
    while (first + 1 < path_.poses.size() &&
      std::hypot(path_.poses[first].pose.position.x - r->x, path_.poses[first].pose.position.y - r->y) < 0.10)
    {
      ++first;
    }
    req->path.poses.erase(req->path.poses.begin(), req->path.poses.begin() + static_cast<long>(first));
  }
  req->max_cost = 254;               // same rule as the planner's footprint check
  req->consider_unknown_as_obstacle = false;
  req->footprint = "";
  req->stop_at_first_collision = true;
  req->max_lookahead_distance = config_.recheck_lookahead;
  recheck_pending_ = true;
  const uint64_t id = request_id_;
  valid_client_->async_send_request(
    req, [this, id](rclcpp::Client<nav2_msgs::srv::IsPathValid>::SharedFuture f) {
      recheck_pending_ = false;
      const auto res = f.get();
      if (id != request_id_ || !following_ || mode_ != MissionState::MODE_NORMAL || !res || !res->success) {
        return;
      }
      invalid_in_row_ = res->is_valid ? 0 : invalid_in_row_ + 1;
      if (invalid_in_row_ < config_.recheck_confirm) {
        return;
      }
      const std::string at = res->invalid_pose_indices.empty() ? std::string("?") :
        std::to_string(res->invalid_pose_indices.front());
      RCLCPP_WARN(node_.get_logger(), "path blocked ahead (pose %s of %zu): stop and replan", at.c_str(),
        path_.poses.size());
      follow_.cancel();
      report(EventType::TrackResult, TrackOutcome::PathBlocked, 0, "path blocked at pose " + at);
    });
}

// ---- following -----------------------------------------------------------------------------------------

void PathTracker::start(uint64_t request_id, const nav_msgs::msg::Path & path, double path_length, bool approach)
{
  cancel();
  request_id_ = request_id;
  running_ = true;
  path_ = path;
  use_approach_ = approach;
  invalid_in_row_ = 0;
  stuck_reported_ = false;
  stuck_since_ = rclcpp::Time(0, 0, node_.get_clock()->get_clock_type());
  if (approach && path_length <= config_.approach_distance) {
    follow(config_.approach, MissionState::MODE_APPROACH);
  } else {
    follow(config_.normal, MissionState::MODE_NORMAL);
  }
}

void PathTracker::follow(const DriveModeIds & ids, uint8_t mode)
{
  mode_ = mode;
  following_ = true;
  FollowPath::Goal g;
  g.path = path_;
  g.controller_id = ids.controller_id;
  g.goal_checker_id = ids.goal_checker_id;
  g.progress_checker_id = ids.progress_checker_id;
  const uint64_t id = request_id_;
  RCLCPP_INFO(node_.get_logger(), "follow path (%zu poses) with %s / %s / %s", path_.poses.size(),
    ids.controller_id.c_str(), ids.goal_checker_id.c_str(), ids.progress_checker_id.c_str());
  // A second send() preempts the running Nav2 goal: controller_server takes the new ids with the same path.
  follow_.send(
    g,
    [this, id](const ActionCall<FollowPath>::Result & r) {
      if (id != request_id_) {
        return;
      }
      following_ = false;
      if (r.code == rclcpp_action::ResultCode::SUCCEEDED) {
        report(EventType::TrackResult, TrackOutcome::Arrived, 0, "");
      } else {
        report(EventType::TrackResult, TrackOutcome::Nav2Failed, r.result ? r.result->error_code : 0,
          r.result ? r.result->error_msg : "");
      }
    },
    [this, id](const std::string & why) {
      if (id == request_id_) {
        following_ = false;
        report(EventType::Error, TrackOutcome::Nav2Failed, 0, why);
      }
    },
    [this, id](ActionCall<FollowPath>::FeedbackPtr f) {
      if (id != request_id_ || !use_approach_ || mode_ != MissionState::MODE_NORMAL) {
        return;
      }
      const auto & t = f->tracking_feedback;
      const double remaining = t.remaining_path_length > 0.0 ? t.remaining_path_length : t.distance_to_goal;
      if (remaining <= config_.approach_distance) {
        follow(config_.approach, MissionState::MODE_APPROACH);
      }
    });
}

void PathTracker::start_retreat(uint64_t request_id)
{
  cancel();
  request_id_ = request_id;
  running_ = true;
  mode_ = MissionState::MODE_RETREAT;
  BackUp::Goal g;
  g.target.x = config_.retreat_distance;
  g.speed = config_.retreat_speed;
  g.time_allowance = rclcpp::Duration::from_seconds(3.0 * config_.retreat_distance / config_.retreat_speed + 5.0);
  const uint64_t id = request_id;
  backup_.send(
    g,
    [this, id](const ActionCall<BackUp>::Result & r) {
      if (id != request_id_) {
        return;
      }
      if (r.code == rclcpp_action::ResultCode::SUCCEEDED) {
        report(EventType::TrackResult, TrackOutcome::Arrived, 0, "");
      } else {
        report(EventType::TrackResult, TrackOutcome::BackupFailed, r.result ? r.result->error_code : 0,
          r.result ? r.result->error_msg : "");
      }
    },
    [this, id](const std::string & why) {
      if (id == request_id_) {
        report(EventType::Error, TrackOutcome::BackupFailed, 0, why);
      }
    });
}

void PathTracker::cancel()
{
  running_ = false;
  following_ = false;
  mode_ = MissionState::MODE_NONE;
  follow_.cancel();
  backup_.cancel();
  spin_.cancel();
  drive_.cancel();
}

void PathTracker::report(EventType type, TrackOutcome outcome, uint16_t nav2_error, const std::string & detail)
{
  if (!running_) {
    return;
  }
  if (type != EventType::TrackStuck) {
    running_ = false;
    following_ = false;
    mode_ = MissionState::MODE_NONE;
  }
  Event e;
  e.type = type;
  e.module = Module::Track;
  e.request_id = request_id_;
  e.track = outcome;
  e.nav2_error = nav2_error;
  e.detail = detail;
  sink_(e);
}

// ---- stuck detection (docs 4.3): the controller asks to move, nothing reaches the wheels -----------------

void PathTracker::on_command(double v, double w)
{
  if (moving(v, w)) {
    last_command_moving_ = node_.now();
  }
}

void PathTracker::on_output(double v, double w)
{
  if (moving(v, w)) {
    last_output_moving_ = node_.now();
  }
}

void PathTracker::watch_stuck()
{
  const auto now = node_.now();
  const bool commanding = last_command_moving_.nanoseconds() != 0 && (now - last_command_moving_).seconds() < 0.3;
  const bool blocked = last_output_moving_.nanoseconds() == 0 || (now - last_output_moving_).seconds() > 0.3;
  if (!following_ || !commanding || !blocked) {
    stuck_since_ = rclcpp::Time(0, 0, now.get_clock_type());
    return;
  }
  if (stuck_since_.nanoseconds() == 0) {
    stuck_since_ = now;
  } else if (!stuck_reported_ && (now - stuck_since_).seconds() >= config_.stuck_time) {
    stuck_reported_ = true;
    RCLCPP_WARN(node_.get_logger(), "stuck: %s moves, %s has been zero for %.1f s", config_.command_topic.c_str(),
      config_.output_topic.c_str(), config_.stuck_time);
    report(EventType::TrackStuck, TrackOutcome::Nav2Failed, 0, "stuck");
  }
}

// ---- unstick (K6, P6) ------------------------------------------------------------------------------------

double PathTracker::freer_side() const
{
  const auto scan = robot_.scan();
  if (!scan) {
    return 1.0;
  }
  // Bearing of the scan frame in base_link (the LDS may be mounted turned).
  double offset = 0.0;
  if (const auto t = robot_.lookup(robot_.base_frame(), scan->header.frame_id,
      rclcpp::Time(0, 0, node_.get_clock()->get_clock_type())))
  {
    offset = yaw_of(t->transform.rotation);
  }
  double left = std::numeric_limits<double>::max();
  double right = std::numeric_limits<double>::max();
  for (size_t i = 0; i < scan->ranges.size(); ++i) {
    const double r = scan->ranges[i];
    if (!std::isfinite(r) || r < scan->range_min || r > scan->range_max) {
      continue;
    }
    const double a = std::atan2(std::sin(scan->angle_min + i * scan->angle_increment + offset),
      std::cos(scan->angle_min + i * scan->angle_increment + offset));
    const double deg = std::fabs(a) * 180.0 / M_PI;
    if (deg < 20.0 || deg > 160.0) {
      continue;
    }
    (a > 0 ? left : right) = std::min(a > 0 ? left : right, r);
  }
  return left >= right ? 1.0 : -1.0;
}

void PathTracker::unstick(std::function<void()> done)
{
  spin(freer_side() * config_.unstick_angle, true, std::move(done));
}

void PathTracker::turn_around(std::function<void(bool, const std::string &)> done)
{
  auto attempt = std::make_shared<std::function<void(double, bool)>>();
  *attempt = [this, done, attempt](double angle, bool retry) {
      Spin::Goal g;
      g.target_yaw = static_cast<float>(angle);
      g.time_allowance = rclcpp::Duration::from_seconds(15.0);
      RCLCPP_INFO(node_.get_logger(), "turn around: spin %.0f deg", angle * 180.0 / M_PI);
      spin_.send(
        g,
        [this, done, attempt, angle, retry](const ActionCall<Spin>::Result & r) {
          if (r.code == rclcpp_action::ResultCode::SUCCEEDED) {
            done(true, "");
          } else if (retry) {
            (*attempt)(-angle, false);
          } else {
            done(false, "spin refused both ways");
          }
        },
        [done](const std::string & why) {done(false, why);});
    };
  (*attempt)(M_PI, true);
}

void PathTracker::drive_straight(double distance, std::function<void(bool, const std::string &)> done)
{
  const double d = std::fabs(distance);
  RCLCPP_INFO(node_.get_logger(), "room to turn: drive %s %.2f m", distance >= 0.0 ? "forward" : "backward", d);
  const auto result = [done](auto code, uint16_t error, const std::string & msg) {
      if (code == rclcpp_action::ResultCode::SUCCEEDED) {
        done(true, "");
      } else {
        done(false, "refused or stopped (" + std::to_string(error) + " " + msg + ")");
      }
    };
  if (distance >= 0.0) {
    DriveOnHeading::Goal g;
    g.target.x = d;
    g.speed = static_cast<float>(config_.clear_speed);
    g.time_allowance = rclcpp::Duration::from_seconds(3.0 * d / config_.clear_speed + 5.0);
    drive_.send(
      g,
      [result](const ActionCall<DriveOnHeading>::Result & r) {
        result(r.code, r.result ? r.result->error_code : 0, r.result ? r.result->error_msg : "");
      },
      [done](const std::string & why) {done(false, why);});
    return;
  }
  BackUp::Goal g;
  g.target.x = d;
  g.speed = static_cast<float>(config_.retreat_speed);
  g.time_allowance = rclcpp::Duration::from_seconds(3.0 * d / config_.retreat_speed + 5.0);
  backup_.send(
    g,
    [result](const ActionCall<BackUp>::Result & r) {
      result(r.code, r.result ? r.result->error_code : 0, r.result ? r.result->error_msg : "");
    },
    [done](const std::string & why) {done(false, why);});
}

void PathTracker::follow_reverse(const nav_msgs::msg::Path & path, std::function<void(bool, const std::string &)> done)
{
  FollowPath::Goal g;
  g.path = path;
  g.controller_id = config_.reverse.controller_id;
  g.goal_checker_id = config_.reverse.goal_checker_id;
  g.progress_checker_id = config_.reverse.progress_checker_id;
  RCLCPP_INFO(node_.get_logger(), "back out along the way in (%zu poses) with %s", path.poses.size(),
    g.controller_id.c_str());
  follow_.send(
    g,
    [done](const ActionCall<FollowPath>::Result & r) {
      if (r.code == rclcpp_action::ResultCode::SUCCEEDED) {
        done(true, "");
      } else {
        done(false, "refused or stopped (" + std::to_string(r.result ? r.result->error_code : 0) + " " +
          (r.result ? r.result->error_msg : std::string()) + ")");
      }
    },
    [done](const std::string & why) {done(false, why);});
}

void PathTracker::spin(double angle, bool retry_other_side, std::function<void()> done)
{
  Spin::Goal g;
  g.target_yaw = static_cast<float>(angle);
  g.time_allowance = rclcpp::Duration::from_seconds(10.0);
  RCLCPP_INFO(node_.get_logger(), "unstick: spin %.0f deg", angle * 180.0 / M_PI);
  spin_.send(
    g,
    [this, angle, retry_other_side, done](const ActionCall<Spin>::Result & r) {
      if (r.code != rclcpp_action::ResultCode::SUCCEEDED && retry_other_side) {
        spin(-angle, false, done);
        return;
      }
      done();
    },
    [this, done](const std::string & why) {
      RCLCPP_WARN(node_.get_logger(), "unstick: %s, plan anyway", why.c_str());
      done();
    });
}

}  // namespace logicat_mission
