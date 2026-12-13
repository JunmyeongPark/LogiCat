#include "logicat_mission/planning/path_tracker.hpp"

#include <cmath>
#include <limits>

namespace logicat_mission
{

namespace
{
PathTrackerConfig read_config(rclcpp::Node & node)
{
  PathTrackerConfig c;
  c.approach_distance = node.declare_parameter("path_tracker.approach_distance", c.approach_distance);
  c.retreat_distance = node.declare_parameter("path_tracker.retreat_distance", c.retreat_distance);
  c.unstick_angle = node.declare_parameter("path_tracker.unstick_angle", c.unstick_angle);
  c.stuck_time = node.declare_parameter("path_tracker.stuck.time", c.stuck_time);
  c.box_hold_time = node.declare_parameter("path_tracker.stuck.box_hold_time", c.box_hold_time);
  c.box_hold_margin = node.declare_parameter("path_tracker.stuck.box_hold_margin", c.box_hold_margin);
  c.recheck_period = node.declare_parameter("path_tracker.recheck.period", c.recheck_period);
  c.recheck_confirm = static_cast<int>(node.declare_parameter("path_tracker.recheck.confirm",
    static_cast<int64_t>(c.recheck_confirm)));
  c.recheck_lookahead = node.declare_parameter("path_tracker.recheck.lookahead", c.recheck_lookahead);
  c.recheck_skip = node.declare_parameter("path_tracker.recheck.skip", c.recheck_skip);
  c.recheck_approach = node.declare_parameter("path_tracker.recheck.approach", c.recheck_approach);
  c.response_timeout = node.declare_parameter("path_tracker.response_timeout", c.response_timeout);
  c.reverse_margin = node.declare_parameter("path_tracker.reverse.margin", c.reverse_margin);
  c.reverse_side_margin = node.declare_parameter("path_tracker.reverse.side_margin", c.reverse_side_margin);
  c.reverse_footprint_back = node.declare_parameter("path_tracker.reverse.footprint_back", c.reverse_footprint_back);
  c.reverse_footprint_half_width =
    node.declare_parameter("path_tracker.reverse.footprint_half_width", c.reverse_footprint_half_width);
  return c;
}

bool moving(double v, double w) {return std::fabs(v) > 0.005 || std::fabs(w) > 0.02;}

std::vector<Pose2D> to_poses(const nav_msgs::msg::Path & path)
{
  std::vector<Pose2D> out;
  out.reserve(path.poses.size());
  for (const auto & p : path.poses) {
    out.push_back(Pose2D{p.pose.position.x, p.pose.position.y, yaw_of(p.pose.orientation)});
  }
  return out;
}
}  // namespace

PathTracker::PathTracker(
  rclcpp::Node & node, EventSink sink, RobotState & robot, const ObstacleGrid & grid, PlanningIO & io)
: node_(node), sink_(std::move(sink)), robot_(robot), grid_(grid), io_(io), config_(read_config(node)),
  sent_at_(0, 0, node.get_clock()->get_clock_type()),
  last_commanding_(0, 0, node.get_clock()->get_clock_type()),
  last_output_moving_(0, 0, node.get_clock()->get_clock_type()),
  stuck_since_(0, 0, node.get_clock()->get_clock_type()),
  last_recheck_(0, 0, node.get_clock()->get_clock_type())
{
  // Ids continue from the clock so a restarted mission_node never reuses the id of a goal control still runs.
  next_id_ = static_cast<uint32_t>((node.now().nanoseconds() / 1000000) & 0x3fffffff);
}

// ---- sending ---------------------------------------------------------------------------------------------

uint32_t PathTracker::send(TrackGoal g, Kind kind, Done done)
{
  if (goal_id_ != 0) {
    stopped_.insert(goal_id_);   // replaced: control ends it CANCELED
  }
  g.id = ++next_id_;
  goal_id_ = g.id;
  kind_ = kind;
  done_ = std::move(done);
  sent_at_ = io_.now();
  status_seen_ = false;
  commanding_ = false;
  stuck_reported_ = false;
  stuck_since_ = rclcpp::Time(0, 0, sent_at_.get_clock_type());
  blocked_in_row_ = 0;
  io_.send_track(g);
  return g.id;
}

void PathTracker::stop_current()
{
  if (goal_id_ == 0) {
    return;
  }
  stopped_.insert(goal_id_);
  TrackGoal g;
  g.mode = TrackGoal::STOP;
  g.id = ++next_id_;
  io_.send_track(g);
  goal_id_ = 0;
  kind_ = Kind::None;
  done_ = nullptr;
  if (stopped_.size() > 64) {
    stopped_.erase(stopped_.begin());
  }
}

void PathTracker::start(uint64_t request_id, const nav_msgs::msg::Path & path, double /*path_length*/, bool approach,
  double pre_spin, double unchecked_tail)
{
  request_id_ = request_id;
  running_ = true;
  path_ = to_poses(path);
  approach_ = approach;
  unchecked_tail_ = unchecked_tail >= 0.0 ? unchecked_tail : approach ? config_.approach_distance : 0.0;
  mode_ = MissionState::MODE_NORMAL;
  TrackGoal g;
  g.mode = TrackGoal::NORMAL;
  g.path = path;
  g.approach_distance = approach ? static_cast<float>(config_.approach_distance) : 0.0f;
  g.precise_end = approach;
  const auto follow = [this, g, approach]() {
      RCLCPP_INFO(node_.get_logger(), "track: follow %zu poses%s", g.path.poses.size(),
        approach ? ", APPROACH for the last part" : "");
      send(g, Kind::Follow);
    };
  if (std::fabs(pre_spin) < 1e-3) {
    follow();
    return;
  }
  // The shorter start turn sweeps a wall or a box (path_planner start_turn_ok): turn the other way first, then the
  // path starts straight ahead (no start turn left).
  RCLCPP_INFO(node_.get_logger(), "track: turn %.0f deg on the spot first (the other way round)",
    pre_spin * 180.0 / M_PI);
  TrackGoal s;
  s.mode = TrackGoal::SPIN;
  s.angle = static_cast<float>(pre_spin);
  send(s, Kind::Motion, [this, request_id, follow](bool ok, const std::string & why) {
      if (!running_ || request_id_ != request_id) {
        return;
      }
      if (!ok) {   // K14: plan again from where it stands
        report(EventType::TrackResult, TrackOutcome::PathBlocked, 0, "start turn the other way round: " + why);
        return;
      }
      follow();
    });
}

void PathTracker::start_retreat(uint64_t request_id)
{
  request_id_ = request_id;
  running_ = true;
  path_.clear();
  mode_ = MissionState::MODE_RETREAT;
  double d = config_.retreat_distance;
  if (d > 0.0 && config_.reverse_margin >= 0.0) {
    const double room = room_behind(d);
    if (room < d - 1e-3) {
      d = room < 0.01 ? 0.0 : room;
      RCLCPP_WARN(node_.get_logger(), "retreat: %.2f m room behind, back up %.2f m of %.2f", room, d,
        config_.retreat_distance);
    }
  }
  TrackGoal g;
  g.mode = TrackGoal::STRAIGHT;
  g.distance = static_cast<float>(-d);   // 0: control ends it at once
  send(g, Kind::Retreat);
}

bool PathTracker::rear_clear_at(const Pose2D & p) const
{
  return grid_.rear_clear(p, config_.reverse_footprint_back, config_.reverse_footprint_half_width,
           config_.reverse_margin, config_.reverse_side_margin, true);
}

double PathTracker::room_behind(double want) const
{
  const auto r = robot_.pose();
  if (!r) {
    return want;   // nothing to check against (like no map)
  }
  return grid_.rear_room(*r, want, config_.reverse_footprint_back, config_.reverse_footprint_half_width,
           config_.reverse_margin, config_.reverse_side_margin, true);
}

void PathTracker::drive_straight(double distance, Done done)
{
  if (distance < 0.0 && config_.reverse_margin >= 0.0) {
    const double room = room_behind(-distance);
    if (room < 0.01) {
      RCLCPP_WARN(node_.get_logger(), "drive backward %.2f m: no room behind (map, LiDAR cells, objects)", -distance);
      done(false, "no room behind");
      return;
    }
    if (room < -distance - 1e-3) {
      RCLCPP_WARN(node_.get_logger(), "drive backward: only %.2f m of %.2f m room behind", room, -distance);
      distance = -room;
    }
  }
  RCLCPP_INFO(node_.get_logger(), "room to turn: drive %s %.2f m", distance >= 0.0 ? "forward" : "backward",
    std::fabs(distance));
  TrackGoal g;
  g.mode = TrackGoal::STRAIGHT;
  g.distance = static_cast<float>(distance);
  send(g, Kind::Motion, std::move(done));
}

void PathTracker::follow_reverse(const nav_msgs::msg::Path & path, Done done)
{
  nav_msgs::msg::Path kept = path;
  if (config_.reverse_margin >= 0.0) {   // cut the way back before the first pose whose rear is not clear
    size_t n = 0;
    for (const auto & ps : path.poses) {
      const auto & q = ps.pose.orientation;
      const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      if (!rear_clear_at(Pose2D{ps.pose.position.x, ps.pose.position.y, yaw})) {
        break;
      }
      ++n;
    }
    if (n < 2) {
      RCLCPP_WARN(node_.get_logger(), "back out along the way in: no room behind");
      done(false, "no room behind");
      return;
    }
    if (n < path.poses.size()) {
      RCLCPP_WARN(node_.get_logger(), "back out along the way in: %zu of %zu poses clear behind", n,
        path.poses.size());
      kept.poses.resize(n);
    }
  }
  RCLCPP_INFO(node_.get_logger(), "back out along the way in (%zu poses)", kept.poses.size());
  TrackGoal g;
  g.mode = TrackGoal::REVERSE;
  g.path = kept;
  g.precise_end = true;
  send(g, Kind::Motion, std::move(done));
}

void PathTracker::spin(double angle, bool retry_other_side, std::function<void()> done)
{
  RCLCPP_INFO(node_.get_logger(), "unstick: spin %.0f deg", angle * 180.0 / M_PI);
  TrackGoal g;
  g.mode = TrackGoal::SPIN;
  g.angle = static_cast<float>(angle);
  send(g, Kind::Motion, [this, angle, retry_other_side, done](bool ok, const std::string & why) {
      if (!ok && retry_other_side) {
        spin(-angle, false, done);
        return;
      }
      if (!ok) {
        RCLCPP_WARN(node_.get_logger(), "unstick: %s, plan anyway", why.c_str());
      }
      done();
    });
}

void PathTracker::unstick(std::function<void()> done)
{
  spin(freer_side() * config_.unstick_angle, true, std::move(done));
}

void PathTracker::turn_around(Done done)
{
  auto attempt = std::make_shared<std::function<void(double, bool)>>();
  *attempt = [this, done, attempt](double angle, bool retry) {
      RCLCPP_INFO(node_.get_logger(), "turn around: spin %.0f deg", angle * 180.0 / M_PI);
      TrackGoal g;
      g.mode = TrackGoal::SPIN;
      g.angle = static_cast<float>(angle);
      send(g, Kind::Motion, [done, attempt, angle, retry](bool ok, const std::string &) {
          if (ok) {
            done(true, "");
          } else if (retry) {
            (*attempt)(-angle, false);
          } else {
            done(false, "spin refused both ways");
          }
        });
    };
  (*attempt)(freer_side() * M_PI, true);   // the freer side first (2026-12-11: was always left), else the other
}

void PathTracker::cancel()
{
  running_ = false;
  mode_ = MissionState::MODE_NONE;
  stop_current();
}

// ---- answers -----------------------------------------------------------------------------------------------

void PathTracker::on_status(const TrackStatus & s)
{
  if (s.id != goal_id_ || kind_ == Kind::None) {
    return;   // an old goal (replaced or stopped) or someone else's
  }
  status_seen_ = true;
  switch (s.state) {
    case TrackStatus::RUNNING:
      commanding_ = s.commanding;
      if (commanding_) {
        last_commanding_ = io_.now();
      }
      if (kind_ == Kind::Follow) {
        mode_ = s.mode == TrackStatus::MODE_APPROACH ? MissionState::MODE_APPROACH : MissionState::MODE_NORMAL;
      }
      return;
    case TrackStatus::SUCCEEDED:
      finish(true, 0, "", false);
      return;
    case TrackStatus::FAILED:
      finish(false, s.error_code, s.detail.empty() ? "control failed" : s.detail, false);
      return;
    default:   // CANCELED although we did not stop it (e-stop, another planner)
      finish(false, 0, "canceled by control" + (s.detail.empty() ? std::string() : ": " + s.detail), true);
      return;
  }
}

void PathTracker::finish(bool ok, uint16_t code, const std::string & detail, bool canceled_by_other)
{
  const Kind kind = kind_;
  Done done = std::move(done_);
  kind_ = Kind::None;
  goal_id_ = 0;
  done_ = nullptr;
  commanding_ = false;
  if (kind == Kind::Motion) {
    if (done) {
      done(ok, ok ? "" : detail + (code ? " (" + std::to_string(code) + ")" : ""));
    }
    return;
  }
  if (ok) {
    report(EventType::TrackResult, TrackOutcome::Arrived, 0, "");
  } else if (canceled_by_other) {
    report(EventType::Error, kind == Kind::Retreat ? TrackOutcome::BackupFailed : TrackOutcome::Nav2Failed, 0,
      detail);
  } else {
    report(EventType::TrackResult, kind == Kind::Retreat ? TrackOutcome::BackupFailed : TrackOutcome::Nav2Failed,
      code, detail);
  }
}

void PathTracker::on_cmd_vel(double v, double w, const rclcpp::Time & received)
{
  if (moving(v, w)) {
    last_output_moving_ = received;
  }
}

void PathTracker::tick()
{
  const auto now = io_.now();
  if (kind_ != Kind::None && !status_seen_ && config_.response_timeout > 0.0 &&
    (now - sent_at_).seconds() > config_.response_timeout)
  {
    const bool follow = kind_ != Kind::Motion;
    stop_current();
    if (follow) {
      report(EventType::Error, TrackOutcome::Nav2Failed, 0, "control does not answer");
    }
    return;
  }
  watch_stuck();
  if (config_.recheck_period > 0.0 && (now - last_recheck_).seconds() >= config_.recheck_period) {
    last_recheck_ = now;
    recheck_path();
  }
}

void PathTracker::report(EventType type, TrackOutcome outcome, uint16_t code, const std::string & detail)
{
  if (!running_) {
    return;
  }
  if (type != EventType::TrackStuck) {
    running_ = false;
    mode_ = MissionState::MODE_NONE;
  }
  Event e;
  e.type = type;
  e.module = Module::Track;
  e.request_id = request_id_;
  e.track = outcome;
  e.nav2_error = code;
  e.detail = detail;
  sink_(e);
}

// ---- re-check of the path ahead (K14), NORMAL and APPROACH mode ------------------------------------------------

void PathTracker::recheck_path()
{
  // APPROACH too (real robot 2026-12-10: a 0.29 m path to an object ran all in APPROACH, nothing re-checked)
  if (kind_ != Kind::Follow || path_.empty() || (mode_ != MissionState::MODE_NORMAL &&
    (mode_ != MissionState::MODE_APPROACH || !config_.recheck_approach)))
  {
    return;
  }
  size_t first = 0;
  if (const auto r = robot_.pose()) {
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < path_.size(); ++i) {
      const double d = std::hypot(path_[i].x - r->x, path_[i].y - r->y);
      if (d < best) {
        best = d;
        first = i;
      }
    }
    while (first + 1 < path_.size() && std::hypot(path_[first].x - r->x, path_[first].y - r->y) < config_.recheck_skip) {
      ++first;
    }
  }
  // Leave out the straight approach at the end (it stands right at the object or bin on purpose).
  size_t last = path_.size();
  double tail = 0.0;
  while (unchecked_tail_ > 0.0 && last > 1 && tail < unchecked_tail_ - 1e-6) {
    tail += std::hypot(path_[last - 1].x - path_[last - 2].x, path_[last - 1].y - path_[last - 2].y);
    --last;
  }
  if (last <= first) {
    return;   // the rest is the straight approach
  }
  std::vector<Pose2D> ahead;
  double along = 0.0;
  for (size_t i = first; i < last; ++i) {
    if (i > first) {
      along += std::hypot(path_[i].x - path_[i - 1].x, path_[i].y - path_[i - 1].y);
    }
    if (config_.recheck_lookahead >= 0.0 && along > config_.recheck_lookahead) {
      break;
    }
    ahead.push_back(path_[i]);
  }
  // APPROACH: the body rectangle on map, LiDAR and camera cells (no padding: it drives close to things on purpose,
  // the drive padding there refused objects in corners). NORMAL: the drive grid, as planned.
  std::optional<size_t> blocked;
  if (mode_ == MissionState::MODE_APPROACH) {
    for (size_t i = 0; i < ahead.size() && !blocked; ++i) {
      if (!grid_.footprint_clear(ahead[i], fp_back_, fp_front_, fp_half_, 0.0, true)) {
        blocked = i;
      }
    }
  } else {
    blocked = grid_.first_blocked(ahead);
  }
  blocked_in_row_ = blocked ? blocked_in_row_ + 1 : 0;
  if (blocked_in_row_ < config_.recheck_confirm) {
    return;
  }
  const size_t at = first + *blocked;
  RCLCPP_WARN(node_.get_logger(), "path blocked ahead (pose %zu of %zu): stop and replan", at, path_.size());
  stop_current();
  report(EventType::TrackResult, TrackOutcome::PathBlocked, 0, "path blocked at pose " + std::to_string(at));
}

// ---- stuck (docs 4.3): control commands motion, nothing reaches the wheels ---------------------------------------

void PathTracker::watch_stuck()
{
  const auto now = io_.now();
  const bool commanding = commanding_ && last_commanding_.nanoseconds() != 0 &&
    (now - last_commanding_).seconds() < 0.3;
  const bool blocked = last_output_moving_.nanoseconds() == 0 || (now - last_output_moving_).seconds() > 0.3;
  if (kind_ != Kind::Follow || !commanding || !blocked) {
    stuck_since_ = rclcpp::Time(0, 0, now.get_clock_type());
    if (box_hold_logged_ && commanding && !blocked) {
      RCLCPP_INFO(node_.get_logger(), "box hold over: moving again");
    }
    box_hold_logged_ = false;
    return;
  }
  if (stuck_since_.nanoseconds() == 0) {
    stuck_since_ = now;
  } else if (!stuck_reported_ && (now - stuck_since_).seconds() >= config_.stuck_time) {
    const auto r = robot_.pose();
    const double held = (now - stuck_since_).seconds();
    if (config_.box_hold_time > 0.0 && r && held < config_.stuck_time + config_.box_hold_time &&
      grid_.lidar_only_near(*r, fp_back_, fp_front_, fp_half_, config_.box_hold_margin))
    {
      if (!box_hold_logged_) {
        box_hold_logged_ = true;
        RCLCPP_WARN(node_.get_logger(), "held at a box (the LiDAR sees it, the map has none there): wait up to %.0f s "
          "for it to be taken away", config_.box_hold_time);
      }
      return;
    }
    stuck_reported_ = true;
    RCLCPP_WARN(node_.get_logger(), "stuck: control commands motion, /cmd_vel has been zero for %.1f s",
      config_.stuck_time);
    report(EventType::TrackStuck, TrackOutcome::Nav2Failed, 0, "stuck");
  }
}

// ---- unstick (K6, P6) ------------------------------------------------------------------------------------------

double PathTracker::freer_side() const
{
  const auto scan = robot_.scan();
  if (!scan) {
    return 1.0;
  }
  double offset = 0.0;   // bearing of the scan frame in base_link (the LDS may be mounted turned)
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

}  // namespace logicat_mission
