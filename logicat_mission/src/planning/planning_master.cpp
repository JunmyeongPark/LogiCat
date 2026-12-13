#include "logicat_mission/planning/planning_master.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <iomanip>
#include <sstream>

using logicat_interfaces::msg::MissionEvent;

namespace logicat_mission
{

namespace
{
const char * module_name(Module m)
{
  switch (m) {
    case Module::Search: return "search";
    case Module::Plan: return "plan";
    case Module::Track: return "track";
    case Module::Pick: return "pick";
    case Module::Place: return "place";
    case Module::Recovery: return "recovery";
    default: return "-";
  }
}

const char * task_name(TaskKind k)
{
  switch (k) {
    case TaskKind::SearchViewpoint: return "viewpoint";
    case TaskKind::Object: return "object";
    case TaskKind::Bin: return "bin";
    case TaskKind::Retreat: return "retreat";
    case TaskKind::Home: return "home";
    default: return "none";
  }
}

const char * phase_name(Phase p)
{
  switch (p) {
    case Phase::Route: return "route";
    case Phase::Deliver: return "deliver";
    case Phase::Explore: return "explore";
    case Phase::Return: return "return";
    default: return "?";
  }
}

const char * mode_name(uint8_t m)
{
  switch (m) {
    case MissionState::MODE_NORMAL: return "normal";
    case MissionState::MODE_APPROACH: return "approach";
    case MissionState::MODE_RETREAT: return "retreat";
    default: return "none";
  }
}
}  // namespace

PlanningMaster::PlanningMaster(const rclcpp::NodeOptions & options)
: Node("planning_master", options),
  in_odom_time_(0, 0, get_clock()->get_clock_type()),
  in_cmd_vel_time_(0, 0, get_clock()->get_clock_type()),
  last_drive_detect_(0, 0, get_clock()->get_clock_type()),
  last_publish_(0, 0, get_clock()->get_clock_type()),
  last_state_pub_(0, 0, get_clock()->get_clock_type()),
  deadline_(0, 0, get_clock()->get_clock_type()),
  grip_empty_since_(0, 0, get_clock()->get_clock_type())
{
  const double rate = declare_parameter("rate", 10.0);
  MissionLimits limits;
  const auto limit = [this](const char * name, int def) {return static_cast<uint8_t>(declare_parameter(name, def));};
  limits.plan_attempts = limit("limits.plan_attempts", limits.plan_attempts);
  limits.track_replans = limit("limits.track_replans", limits.track_replans);
  limits.reobserve = limit("limits.reobserve", limits.reobserve);
  limits.grasp_retries = limit("limits.grasp_retries", limits.grasp_retries);
  limits.fine_approach = limit("limits.fine_approach", limits.fine_approach);
  limits.faults_per_mission = limit("limits.faults_per_mission", limits.faults_per_mission);
  limits.frontier_goals = limit("limits.frontier_goals", limits.frontier_goals);
  limits.blocked_replans = limit("limits.blocked_replans", limits.blocked_replans);
  limits.swaps = limit("limits.swaps", limits.swaps);
  limits.frontier_skips = limit("limits.frontier_skips", limits.frontier_skips);
  limits.bin_view_tries = limit("limits.bin_view_tries", limits.bin_view_tries);
  limits.bin_view_retries = limit("limits.bin_view_retries", limits.bin_view_retries);
  limits.place_retries = limit("limits.place_retries", limits.place_retries);
  limits.scan_at_stops = declare_parameter("search.scan_at_stops", false);
  limits.scan_at_start = declare_parameter("search.scan_at_start", false);
  arm_travel_tolerance_ = declare_parameter("arm.travel_tolerance", arm_travel_tolerance_);
  auto & to = timeouts_;
  to.search = declare_parameter("timeouts.search", to.search);
  to.plan = declare_parameter("timeouts.plan", to.plan);
  to.unstick = declare_parameter("timeouts.unstick", to.unstick);
  to.track_min = declare_parameter("timeouts.track_min", to.track_min);
  to.track_factor = declare_parameter("timeouts.track_factor", to.track_factor);
  to.track_speed = declare_parameter("timeouts.track_speed", to.track_speed);
  to.retreat = declare_parameter("timeouts.retreat", to.retreat);
  to.pick = declare_parameter("timeouts.pick", to.pick);
  to.place = declare_parameter("timeouts.place", to.place);
  to.recovery = declare_parameter("timeouts.recovery", to.recovery);
  to.turn = declare_parameter("timeouts.turn", to.turn);
  to.clear_move = declare_parameter("timeouts.clear_move", to.clear_move);
  grip_lost_time_ = declare_parameter("grip.lost_time", grip_lost_time_);

  // Planning grid (plan 5-2): map + LiDAR + camera layers, two paddings. The paddings MUST be measured (plan S0).
  GridParams gp;
  gp.resolution = declare_parameter("grid.resolution", gp.resolution);
  gp.occupied_from = static_cast<int>(declare_parameter("grid.occupied_from", static_cast<int64_t>(gp.occupied_from)));
  gp.unknown_is_obstacle = declare_parameter("grid.unknown_is_obstacle", gp.unknown_is_obstacle);
  gp.drive_padding = declare_parameter("grid.drive_padding", gp.drive_padding);
  gp.rotate_padding = declare_parameter("grid.rotate_padding", gp.rotate_padding);
  gp.clear_passes = static_cast<int>(declare_parameter("grid.clear_passes", static_cast<int64_t>(gp.clear_passes)));
  gp.scan_max_range = declare_parameter("grid.scan_max_range", gp.scan_max_range);
  gp.map_movable_max = declare_parameter("grid.map_movable_max", gp.map_movable_max);
  gp.map_clear_passes =
    static_cast<int>(declare_parameter("grid.map_clear_passes", static_cast<int64_t>(gp.map_clear_passes)));
  grid_.set_params(gp);   // object_radius below, once target_planner has declared it
  RCLCPP_INFO(get_logger(), "grid %.3f m, drive padding %.3f m, rotate padding %.3f m (measure them), LiDAR cells "
    "cleared after %d passes, map blobs up to %.2f m (boxes) after %d", gp.resolution, gp.drive_padding,
    gp.rotate_padding, gp.clear_passes, gp.map_movable_max, gp.map_clear_passes);

  // /detect (D3: request type) has one client, here. 0 = wait for the server as long as it takes (no timeouts).
  const auto detect_action = declare_parameter("perception.detect_action", std::string("/detect"));
  detect_call_ = std::make_unique<ActionCall<Detect>>(*this, detect_action,
    declare_parameter("perception.server_wait", 0.0));

  // Order matters: later modules read parameters declared by earlier ones (grip.*, search.*, perception.*).
  robot_ = std::make_unique<RobotState>(*this);
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*robot_->tf_buffer(), this, false);
  targets_ = std::make_unique<TargetPlanner>(*this, *robot_);
  gp.object_radius = get_parameter("target_planner.obstacle_radius").as_double();
  grid_.set_params(gp);
  sm_ = std::make_unique<MissionStateMachine>(*targets_, limits);
  sm_->context().objects_goal = static_cast<uint8_t>(declare_parameter("objects_goal", 3));
  arm_ = std::make_unique<ArmMotion>(*this, *robot_, *this);
  auto sink = [this](const Event & e) {post(e);};
  // A box in the way is soon taken away (2026-12-11 rules): when only what the LiDAR sees now blocks the plan (the map
  // and the recorded objects leave a way), plan again every box_wait.period s for up to box_wait.max_time s before
  // the state machine hears of it (and tries other approach directions, skips the target or faults). 0 = off.
  box_wait_max_ = declare_parameter("path_planner.box_wait.max_time", box_wait_max_);
  box_wait_period_ = declare_parameter("path_planner.box_wait.period", box_wait_period_);
  auto plan_sink = [this](const Event & e) {
      if (box_wait_max_ > 0.0 && e.type == EventType::PlanResult && (!e.path_found || !e.footprint_ok) &&
        e.request_id == sm_->context().request_id && sm_->state() == MissionState::PATH_PLANNING && replan_ &&
        planner_->blocked_only_by_lidar())
      {
        const double t = now().seconds();
        if (box_wait_request_ != e.request_id) {
          box_wait_request_ = e.request_id;
          box_wait_since_ = t;
          report_action("box_wait", false, "only a box the LiDAR sees blocks the way (%s): wait up to %.0f s and plan "
            "again every %.1f s", e.detail.empty() ? "no path" : e.detail.c_str(), box_wait_max_, box_wait_period_);
        }
        if (t - box_wait_since_ < box_wait_max_) {
          const uint64_t id = e.request_id;
          after(box_wait_period_, [this, id]() {
              if (sm_->context().request_id == id && sm_->state() == MissionState::PATH_PLANNING && replan_) {
                replan_();
              }
            });
          return;
        }
        report_action("box_wait_over", true, "the box still blocks the way after %.0f s: go on as without a way",
          t - box_wait_since_);
      } else if (box_wait_request_ == e.request_id && e.type == EventType::PlanResult && e.path_found &&
        e.footprint_ok)
      {
        report_action("box_gone", false, "the way is open again after %.1f s", now().seconds() - box_wait_since_);
        box_wait_request_ = 0;
      }
      post(e);
    };
  planner_ = std::make_unique<PathPlanner>(*this, plan_sink, *robot_, grid_);
  tracker_ = std::make_unique<PathTracker>(*this, sink, *robot_, grid_, *this);
  search_ = std::make_unique<Search>(*this, sink, *robot_, *arm_, *targets_, *this);
  coverage_ = std::make_unique<CoverageMap>(*this, *robot_);
  targets_->set_frontier_source(coverage_.get());
  // The approach pose stands right at the object or bin: the body there must not cover an obstacle cell (map, LiDAR,
  // other floor objects), the drive padding does not apply (the old check was the footprint on the map too).
  // Its own margin (target_planner.approach_margin, 2026-12-11): coverage.clear_margin is for turns and straight moves
  // (real maze 0.08), with it a bottle in a corner had no approach heading at all (fake world p3_hidden 2/3).
  declare_parameter("target_planner.approach_margin", 0.01);
  targets_->set_approach_check([this](const Pose2D & p) {
      if (!grid_.has_map()) {
        return coverage_->footprint_clear(p);
      }
      const auto & tp = turn_params_;
      return grid_.footprint_clear(p, tp.footprint_back, tp.footprint_front, tp.footprint_half_width,
        get_parameter("target_planner.approach_margin").as_double(), true);
    }, planner_->config().approach_lead);
  // The planner plans to approach_lead before the approach pose: that goal must be drive-free (A* refuses it
  // otherwise). goal_for prefers such a heading when no heading has room to turn too.
  targets_->set_reach_check([this](const Pose2D & p) {
      const double lead = planner_->config().approach_lead;
      return !grid_.has_map() || grid_.drive_free(p.x - lead * std::cos(p.yaw), p.y - lead * std::sin(p.yaw));
    });
  // Room to turn at the approach pose (real maze 2026-12-10: an approach beside a box, then the next start turn
  // pushed the box): prefer a heading where the robot can turn half a turn on the map (walls, LiDAR) where it stands
  // or after backing out along its straight approach (path_planner.approach_lead); none: the first that fits.
  // The planner's goal (approach_lead before it) must be drive-free too, else the preferred heading is unreachable
  // where the first fit was not (fake world 2026-12-11, p3_random seed 1: a bottle skipped).
  if (declare_parameter("target_planner.approach_turn_room", true)) {
    targets_->set_turn_room_check([this](const Pose2D & p) {
        const auto free = [this](const Pose2D & q) {return free_at(q);};
        const double lead = planner_->config().approach_lead;
        const double c = std::cos(p.yaw);
        const double s = std::sin(p.yaw);
        if (grid_.has_map() && !grid_.drive_free(p.x - lead * c, p.y - lead * s)) {
          return false;
        }
        for (double d = 0.0; d <= lead + 1e-9; d += 0.04) {
          if (can_turn_around(Pose2D{p.x - d * c, p.y - d * s, p.yaw}, free)) {
            return true;
          }
        }
        return false;
      });
  }
  // Views while driving: the arm is in the drive pose (empty-handed; the observation pose since 2026-12-04) or in the
  // carry pose (holding). Mark the polygon of the pose the arm is in now, nothing while it moves between poses.
  // search.unknown_wall_margin (m, 0 = off): an "unknown" sighting with a map wall or a LiDAR obstacle this close is
  // the foot of that wall or box (real maze 2026-12-10: ~30 of them, each looked at again by S3).
  const double wall_margin = declare_parameter("search.unknown_wall_margin", 0.0);
  if (wall_margin > 0.0) {
    search_->set_wall_check([this, wall_margin](double x, double y) {
        return grid_.has_map() && !grid_.footprint_clear(Pose2D{x, y, 0.0}, wall_margin, wall_margin, wall_margin, 0.0,
               false);
      });
  }
  search_->set_view_callback([this](const geometry_msgs::msg::TransformStamped & tf, ViewKind v) {
      if (v != ViewKind::Drive) {
        coverage_->add_view(tf, false);
        return;
      }
      std::vector<double> joints;
      for (const char * name : {"joint1", "joint2", "joint3", "joint4"}) {
        const auto q = robot_->joint(name);
        if (!q) {
          return;
        }
        joints.push_back(*q);
      }
      const auto polygon = coverage_->drive_polygon(joints, arm_->observe_pose());
      if (polygon != ViewPolygon::None) {
        coverage_->add_view(tf, polygon == ViewPolygon::Drive);
      }
    });
  const double drive_rate = declare_parameter("search.drive_detect_rate", 1.0);   // Hz, 0 = off
  drive_detect_period_ = drive_rate > 0.0 ? 1.0 / drive_rate : 0.0;
  pick_ = std::make_unique<Pick>(*this, sink, *robot_, *arm_, *targets_, *this);
  place_ = std::make_unique<Place>(*this, sink, *robot_, *arm_, *targets_, *this);

  // Room to turn (turn_clearance.hpp): the footprint (coverage.footprint_*) on the map + LiDAR layers, the object ring of the
  // obstacle cloud, the put-down point and the retreat after it.
  auto & tp = turn_params_;
  turn_clearance_on_ = declare_parameter("turn_clearance.enabled", turn_clearance_on_);
  tp.footprint_back = get_parameter("coverage.footprint_back").as_double();
  tp.footprint_front = get_parameter("coverage.footprint_front").as_double();
  tp.footprint_half_width = get_parameter("coverage.footprint_half_width").as_double();
  tp.object_radius = get_parameter("target_planner.obstacle_radius").as_double();
  tp.radius = std::hypot(tp.footprint_back, tp.footprint_half_width) + tp.object_radius +
    declare_parameter("turn_clearance.margin", 0.02);
  tp.extra = declare_parameter("turn_clearance.extra", tp.extra);
  start_collision_ = declare_parameter("turn_clearance.start_collision", start_collision_);
  straight_max_length_ = declare_parameter("turn_clearance.straight_approach_max", straight_max_length_);
  tp.max_forward = declare_parameter("turn_clearance.max_forward", tp.max_forward);
  tp.max_backward = declare_parameter("turn_clearance.max_backward", tp.max_backward);
  tp.drop_ahead = get_parameter("place.floor_x").as_double();
  tp.retreat = tracker_->config().retreat_distance;
  targets_->set_approach_footprint(tp);
  planner_->set_footprint(tp.footprint_back, tp.footprint_front, tp.footprint_half_width);
  tracker_->set_footprint(tp.footprint_back, tp.footprint_front, tp.footprint_half_width);
  RCLCPP_INFO(get_logger(), "room to turn: %s, objects closer than %.3f m are moved out first",
    turn_clearance_on_ ? "on" : "off", tp.radius);

  // Inputs (master rule): the callbacks only store, the tick takes them over.
  const auto store = [this](auto & slot, auto m) {
      std::lock_guard<std::mutex> lock(in_mutex_);
      slot = std::move(m);
    };
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
    declare_parameter("topics.odom", std::string("/odom")), rclcpp::SensorDataQoS(),
    [this, store](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      store(in_odom_, std::move(m));
      std::lock_guard<std::mutex> lock(in_mutex_);
      in_odom_time_ = get_clock()->now();
    });
  joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    declare_parameter("topics.joint_states", std::string("/joint_states")), rclcpp::SensorDataQoS(),
    [this, store](sensor_msgs::msg::JointState::ConstSharedPtr m) {store(in_joints_, std::move(m));});
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    declare_parameter("topics.scan", std::string("/scan_filtered")), rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(in_mutex_);
      in_scans_.push_back(std::move(m));
      if (in_scans_.size() > 20) {
        in_scans_.pop_front();
      }
    });
  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    coverage_->map_topic(), rclcpp::QoS(1).reliable().transient_local(),
    [this, store](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {store(in_map_, std::move(m));});
  track_status_sub_ = create_subscription<logicat_interfaces::msg::TrackStatus>(
    declare_parameter("topics.track_status", std::string("/track/status")),
    rclcpp::QoS(20).reliable().transient_local(), [this](logicat_interfaces::msg::TrackStatus::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(in_mutex_);
      in_track_.push_back(*m);
    });
  arm_status_sub_ = create_subscription<logicat_interfaces::msg::ArmStatus>(
    declare_parameter("topics.arm_status", std::string("/arm/status")),
    rclcpp::QoS(20).reliable().transient_local(), [this](logicat_interfaces::msg::ArmStatus::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(in_mutex_);
      in_arm_.push_back(*m);
    });
  // /cmd_vel after collision_monitor (stuck check, docs 4.3)
  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
    declare_parameter("topics.cmd_vel", std::string("/cmd_vel")), rclcpp::QoS(10),
    [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(in_mutex_);
      in_cmd_vel_ = std::make_pair(m->twist.linear.x, m->twist.angular.z);
      in_cmd_vel_time_ = get_clock()->now();
    });
  track_pub_ = create_publisher<logicat_interfaces::msg::TrackGoal>(
    declare_parameter("topics.track_goal", std::string("/track/goal")), rclcpp::QoS(10).reliable());
  arm_pub_ = create_publisher<logicat_interfaces::msg::ArmGoal>(
    declare_parameter("topics.arm_goal", std::string("/arm/goal")), rclcpp::QoS(10).reliable());
  coverage_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
    coverage_->topic(), rclcpp::QoS(1).reliable().transient_local());
  grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
    declare_parameter("grid.topic", std::string("/planning_grid")), rclcpp::QoS(1).reliable().transient_local());

  // hw.run / hw.not_run are edges of the hardware state (9.2.1).
  hw_sub_ = create_subscription<HwState>(
    "/hw/state", rclcpp::QoS(1).reliable().transient_local(), [this](HwState::ConstSharedPtr m) {
      const bool was_run = hw_seen_ && hw_state_ == HwState::RUN;
      const bool is_run = m->state == HwState::RUN;
      hw_state_ = m->state;
      hw_seen_ = true;
      if (is_run != was_run) {
        Event e;
        e.type = is_run ? EventType::HwRun : EventType::HwNotRun;
        post(e);
      }
    });
  state_pub_ = create_publisher<MissionState>("/mission/state", rclcpp::QoS(1).reliable().transient_local());
  objects_pub_ = create_publisher<logicat_interfaces::msg::FloorObjectArray>("/mission/objects",
    rclcpp::QoS(1).reliable().transient_local());
  bins_pub_ = create_publisher<logicat_interfaces::msg::RecycleBinArray>("/mission/bins",
    rclcpp::QoS(1).reliable().transient_local());
  event_pub_ = create_publisher<MissionEvent>("/mission/events", 20);
  reset_srv_ = create_service<std_srvs::srv::Trigger>(
    "/mission/reset",
    [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr r) {
      Event e;
      e.type = EventType::MissionReset;
      post(e);
      r->success = true;
      r->message = "reset queued";
    });
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() {tick();});
  publish_state(true);
  publish_lists(true);
}

void PlanningMaster::drive_detect()
{
  if (drive_detect_busy_ && detect_owner_ != drive_detect_token_) {
    drive_detect_busy_ = false;   // replaced by a search / pick request
  }
  const auto & c = sm_->context();
  if (drive_detect_period_ <= 0.0 || drive_detect_busy_ || sm_->state() != MissionState::PATH_TRACKING ||
    c.task.kind == TaskKind::Retreat || tracker_->mode() != MissionState::MODE_NORMAL ||
    (now() - last_drive_detect_).seconds() < drive_detect_period_)
  {
    return;
  }
  last_drive_detect_ = now();
  Detect::Goal g;
  g.detect_bins = !targets_->bins_confirmed();
  g.frames = 1;
  drive_detect_busy_ = true;
  drive_detect_token_ = detect(
    g,
    [this](const ActionCall<Detect>::Result & r) {
      drive_detect_busy_ = false;
      if (r.result && !is_hardware_code(r.result->fault.code)) {
        search_->register_result(*r.result, ViewKind::Drive, !targets_->bins_confirmed());
      }
    },
    [this](const std::string &) {drive_detect_busy_ = false;});
}

// ---- PlanningIO ----------------------------------------------------------------------------------------------

uint64_t PlanningMaster::after(double seconds, std::function<void()> fn)
{
  const uint64_t token = ++next_timer_token_;
  timers_[token] = {now() + rclcpp::Duration::from_seconds(std::max(0.0, seconds)), std::move(fn)};
  return token;
}

void PlanningMaster::cancel_after(uint64_t token)
{
  timers_.erase(token);
}

void PlanningMaster::send_track(const logicat_interfaces::msg::TrackGoal & g)
{
  track_pub_->publish(g);
}

void PlanningMaster::send_arm(const logicat_interfaces::msg::ArmGoal & g)
{
  arm_pub_->publish(g);
}

uint64_t PlanningMaster::detect(const Detect::Goal & g, DetectDone done, ErrorFn error)
{
  const uint64_t token = ++detect_token_;
  detect_owner_ = token;
  // ActionCall answers in a ROS callback: only store (defer), the module sees the result in the next tick.
  detect_call_->send(
    g,
    [this, token, done](const ActionCall<Detect>::Result & r) {
      defer([this, token, done, r]() {
          if (token == detect_owner_) {
            detect_owner_ = 0;
            done(r);
          }
        });
    },
    [this, token, error](const std::string & why) {
      defer([this, token, error, why]() {
          if (token == detect_owner_) {
            detect_owner_ = 0;
            error(why);
          }
        });
    });
  return token;
}

void PlanningMaster::cancel_detect(uint64_t token)
{
  if (token != 0 && token == detect_owner_) {
    detect_owner_ = 0;
    detect_call_->cancel();
  }
}

void PlanningMaster::defer(std::function<void()> fn)
{
  std::lock_guard<std::mutex> lock(in_mutex_);
  deferred_.push_back(std::move(fn));
}

// ---- tick: inputs -> modules ---------------------------------------------------------------------------------

void PlanningMaster::take_inputs()
{
  nav_msgs::msg::Odometry::ConstSharedPtr odom;
  rclcpp::Time odom_time(0, 0, get_clock()->get_clock_type());
  sensor_msgs::msg::JointState::ConstSharedPtr joints;
  std::deque<sensor_msgs::msg::LaserScan::ConstSharedPtr> scans;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr map;
  std::vector<logicat_interfaces::msg::TrackStatus> track;
  std::vector<logicat_interfaces::msg::ArmStatus> arm;
  std::optional<std::pair<double, double>> cmd_vel;
  rclcpp::Time cmd_vel_time(0, 0, get_clock()->get_clock_type());
  std::deque<std::function<void()>> deferred;
  {
    std::lock_guard<std::mutex> lock(in_mutex_);
    odom.swap(in_odom_);
    odom_time = in_odom_time_;
    joints.swap(in_joints_);
    scans.swap(in_scans_);
    map.swap(in_map_);
    track.swap(in_track_);
    arm.swap(in_arm_);
    cmd_vel.swap(in_cmd_vel_);
    cmd_vel_time = in_cmd_vel_time_;
    deferred.swap(deferred_);
  }
  if (odom) {
    robot_->on_odom(*odom, odom_time);
  }
  if (joints) {
    robot_->on_joints(*joints);
  }
  if (map) {
    coverage_->on_map(*map);
    grid_.set_map(*map);
  }
  for (const auto & sc : scans) {
    robot_->on_scan(sc);
    // LiDAR layer: the sensor pose in the map at the scan time
    if (const auto t = robot_->lookup(robot_->map_frame(), sc->header.frame_id, rclcpp::Time(sc->header.stamp))) {
      grid_.add_scan(Pose2D{t->transform.translation.x, t->transform.translation.y, yaw_of(t->transform.rotation)},
        sc->angle_min, sc->angle_increment, sc->ranges, sc->range_min, sc->range_max);
    }
  }
  targets_->tick();
  update_grid();
  if (cmd_vel) {
    tracker_->on_cmd_vel(cmd_vel->first, cmd_vel->second, cmd_vel_time);
  }
  for (const auto & st : track) {
    tracker_->on_status(st);
  }
  for (const auto & st : arm) {
    arm_->on_status(st);
  }
  for (auto & fn : deferred) {
    fn();
  }
  // after(): due timers, in the order they fall due
  const auto t = now();
  std::vector<std::function<void()>> due;
  for (auto it = timers_.begin(); it != timers_.end();) {
    if (it->second.first <= t) {
      due.push_back(std::move(it->second.second));
      it = timers_.erase(it);
    } else {
      ++it;
    }
  }
  for (auto & fn : due) {
    fn();
  }
  tracker_->tick();
  drive_detect();
}

void PlanningMaster::update_grid()
{
  grid_.set_objects(targets_->obstacle_objects());
  grid_.update();
  coverage_->set_live(grid_);   // boxes move: coverage sees what the LiDAR sees now
  const size_t gone = grid_.map_cleared_cells();
  if (gone != map_cleared_logged_) {
    RCLCPP_INFO(get_logger(), "grid: %zu map box cells seen through by the LiDAR (not counted now; the map is not "
      "changed)", gone);
    map_cleared_logged_ = gone;
  }
}

bool PlanningMaster::free_at(const Pose2D & p) const
{
  if (!grid_.has_map()) {
    return coverage_->footprint_clear(p);
  }
  const auto & tp = turn_params_;
  return grid_.footprint_clear(p, tp.footprint_back, tp.footprint_front, tp.footprint_half_width,
    get_parameter("coverage.clear_margin").as_double());
}

void PlanningMaster::post(const Event & e)
{
  std::lock_guard<std::mutex> lock(queue_mutex_);
  queue_.push_back(e);
}

void PlanningMaster::tick()
{
  take_inputs();
  check_deadline();
  watch_grip();
  std::deque<Event> events;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    events.swap(queue_);
  }
  for (const auto & e : events) {
    if (e.type == EventType::PlanResult && e.module == Module::Plan && e.path_found && !e.footprint_ok &&
      !e.put_down && e.request_id == sm_->context().request_id && sm_->state() == MissionState::PATH_PLANNING &&
      room_to_turn_on_map(e.request_id))
    {
      continue;  // driving straight, then the same goal is planned again
    }
    if (e.type == EventType::PlanResult && e.module == Module::Plan && e.path_found && !e.footprint_ok &&
      !e.put_down && e.request_id == sm_->context().request_id && sm_->state() == MissionState::PATH_PLANNING &&
      straight_approach_instead(e.request_id))
    {
      continue;  // the straight approach goes through the footprint check instead
    }
    if (e.type == EventType::PlanResult && e.module == Module::Plan && e.path_found && !e.footprint_ok &&
      !e.put_down && e.request_id == sm_->context().request_id && sm_->state() == MissionState::PATH_PLANNING &&
      planner_->start_turn_blocked() && planner_->start_turn_hits_object() &&
      sm_->context().task.kind == TaskKind::SearchViewpoint && sm_->context().task.target_id < kBinCheck)
    {
      // Either way the turn would push a recorded floor object (fake world 2026-12-11, p3_random seed 1: a frontier
      // beside a bottle given up as unreachable): a frontier or viewpoint is not worth it, skip it (P4).
      report_action("start_turn_skip", true, "the start turn sweeps a recorded object either way and no move gives "
        "room to turn: skip this viewpoint");
      if (auto t = sm_->handle(e)) {
        apply(*t);
      }
      continue;
    }
    if (e.type == EventType::PlanResult && e.module == Module::Plan && e.path_found && !e.footprint_ok &&
      !e.put_down && e.request_id == sm_->context().request_id && sm_->state() == MissionState::PATH_PLANNING &&
      planner_->start_turn_blocked())
    {
      // Only the start turn: no move gave room (or the moves are used up). Plan anyway, as before the check: in front
      // of a bin a half turn sweeps its face by a centimetre or two (bin_distance 0.25 < corner 0.263).
      report_action("start_turn_warn", true, "the start turn sweeps a wall or a box either way and no move gives room "
        "to turn: plan anyway");
      Event ok = e;
      ok.footprint_ok = true;
      if (auto t = sm_->handle(ok)) {
        apply(*t);
      }
      continue;
    }
    if (auto t = sm_->handle(e)) {
      apply(*t);
    } else if (e.module != Module::None && e.request_id == sm_->context().request_id) {
      RCLCPP_WARN(get_logger(), "%s: %s event ignored in %s (%s)", module_name(e.module),
        e.type == EventType::Error ? "error" : e.type == EventType::Timeout ? "timeout" : "result",
        mission_state_name(sm_->state()), e.detail.c_str());
    }
  }
  publish_state(false);
  publish_lists(false);
  if ((now() - last_publish_).seconds() >= 1.0) {   // coverage and planning grid views, 1 Hz
    last_publish_ = now();
    if (coverage_->has_map()) {
      auto m = coverage_->coverage_msg();
      m.header.stamp = now();
      coverage_pub_->publish(m);
    }
    if (grid_.has_map()) {
      auto m = grid_.to_msg(robot_->map_frame());
      m.header.stamp = now();
      grid_pub_->publish(m);
    }
  }
}

void PlanningMaster::apply(const Transition & t)
{
  if (t.cancel_requests) {
    cancel_all();
  }
  if (t.to == MissionState::FAULT && t.from != MissionState::FAULT) {
    fault_in_ = t.from;
  }
  RCLCPP_INFO(
    get_logger(), "%s -> %s [%s] %s", mission_state_name(t.from), mission_state_name(t.to), t.row.c_str(),
    t.reason.c_str());
  if (t.run_entry) {
    enter(t);
  }
  MissionEvent e;
  e.header.stamp = now();
  e.machine = MissionEvent::MACHINE_MISSION;
  e.from_state = t.from;
  e.to_state = t.to;
  e.reason = t.row + ": " + t.reason;
  e.fault = sm_->context().fault;
  e.state_line = state_line();
  event_pub_->publish(e);
  publish_state(true);
}

// ---- entry actions (9.2.3) ------------------------------------------------------------------------------

void PlanningMaster::enter(const Transition & t)
{
  auto & c = sm_->context();
  const uint64_t id = ++c.request_id;
  deadline_armed_ = false;
  targets_->set_active_object(-1);
  update_grid();   // the camera layer leaves the target out from now on

  switch (t.to) {
    case MissionState::SEARCH:
      // Bin tags are read on every scan until all materials are known (route phase).
      // K1: a few angles in front; in front of a bin (bin check): one look for its tag; else the full scan
      search_->start(id, c.search_bins || !targets_->bins_confirmed(),
        t.row == "K1" ? ScanMode::Narrow :
        c.task.target_id >= kBinCheck && t.row == "K4" && !c.bin_view_wide ? ScanMode::TagOnly : ScanMode::Full);
      arm_deadline(Module::Search, timeouts_.search);
      break;

    case MissionState::PATH_PLANNING: {
        if (c.task.kind == TaskKind::Object) {
          targets_->set_active_object(c.task.target_id);
          update_grid();   // the camera layer leaves the target out from now on
        }
        const auto goal = targets_->goal_for(c.task);
        if (!goal) {
          Event e;
          e.type = EventType::Error;
          e.module = Module::Plan;
          e.request_id = id;
          e.detail = std::string("no goal for the ") + task_name(c.task.kind) + " task";
          post(e);
          break;
        }
        c.task.goal = *goal;   // as chosen (frontier visited / unreachable records); the plan may go to a moved goal
        Pose2D plan_goal = *goal;
        if (turn_clearance_on_ && (c.task.kind == TaskKind::SearchViewpoint || c.task.kind == TaskKind::Home)) {
          // Room to turn at the goal: the robot turns to the goal heading on arrival (2026-12-07). Bin fronts move
          // backward only (closer, the tag falls out of view; docs/sm-scenario-random.md finding 2).
          auto p = turn_params_;
          if (c.task.target_id >= kBinCheck) {
            p.max_forward = 0.0;
          }
          const auto free = [this](const Pose2D & q) {return free_at(q);};
          if (const auto moved = goal_room_to_turn(*goal, targets_->floor_objects(), free, p)) {
            const double d = std::hypot(moved->x - goal->x, moved->y - goal->y);
            if (d > 1e-6) {
              report_action("goal_moved", false, "goal moved %.2f m along its heading: a recorded object lies "
                "within the turning circle there", d);
            }
            plan_goal = *moved;
          } else {
            report_action("goal_turn_warn", true, "a recorded object lies within the turning circle at the goal "
              "and no move along its heading clears it: plan anyway (the turn there may sweep it)");
          }
        }
        auto plan = [this, id, g = plan_goal]() {
            if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
              return;
            }
            const auto & task = sm_->context().task;
            const bool bin_front = task.kind == TaskKind::SearchViewpoint && task.target_id >= kBinCheck;
            // straight in at the end: objects, bins and the bin-front waypoints (they stand inside the bin's padding)
            planner_->start(id, g, task.kind == TaskKind::Object || task.kind == TaskKind::Bin || bin_front);
            arm_deadline(Module::Plan, timeouts_.plan);
          };
        auto unstick_then_plan = [this, id, plan]() {
            if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
              return;
            }
            if (sm_->context().unstick) {  // K6, P6: rotate free first, plan even if that fails
              arm_deadline(Module::Plan, timeouts_.unstick);
              tracker_->unstick(plan);
            } else {
              plan();
            }
          };
        replan_ = plan;
        arm_to_travel_pose(id, [this, id, unstick_then_plan]() {
            // Inside the rotate padding: back out along the path it came by (REVERSE, Pure Pursuit) until it can turn on
            // the spot, then turn (user 2026-12-11). No such path: straight back as before.
            if (const auto back = reverse_to_rotate_free()) {
              nav_msgs::msg::Path path;
              path.header.frame_id = planner_->path().header.frame_id;
              path.header.stamp = now();
              for (const auto & q : *back) {
                geometry_msgs::msg::PoseStamped ps;
                ps.header = path.header;
                ps.pose.position.x = q.x;
                ps.pose.position.y = q.y;
                ps.pose.orientation = quaternion_from_yaw(q.yaw);
                path.poses.push_back(ps);
              }
              report_action("rotate_back_out", false, "inside the rotate padding: back along the way it came (%zu poses), "
                "then turn", back->size());
              arm_deadline(Module::Plan, timeouts_.clear_move);
              tracker_->follow_reverse(path, [this, id, unstick_then_plan](bool ok, const std::string & why) {
                  if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
                    return;
                  }
                  if (!ok) {
                    RCLCPP_WARN(get_logger(), "back along the way it came: %s", why.c_str());
                  }
                  make_room_to_turn(id, unstick_then_plan);
                });
              return;
            }
            if (const double d = rotate_back_out(); d > 0.0) {   // inside the rotate padding: back out of it first
              report_action("rotate_back_out", false, "inside the rotate padding: back up %.2f m, then turn", d);
              arm_deadline(Module::Plan, timeouts_.clear_move);
              tracker_->drive_straight(-d, [this, id, unstick_then_plan](bool ok, const std::string & why) {
                  if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
                    return;
                  }
                  if (!ok) {
                    RCLCPP_WARN(get_logger(), "back up out of the rotate padding: %s", why.c_str());
                  }
                  make_room_to_turn(id, unstick_then_plan);
                });
              return;
            }
            make_room_to_turn(id, unstick_then_plan);
          });
        break;
      }

    case MissionState::PATH_TRACKING:
      if (c.task.kind == TaskKind::Retreat) {
        tracker_->start_retreat(id);
        arm_deadline(Module::Track, timeouts_.retreat);
      } else {
        const bool bin_view = c.task.kind == TaskKind::SearchViewpoint && c.task.target_id >= kBinCheck;
        // bin-front waypoints too: they stand inside the bin's padding (the tracker's re-check leaves the APPROACH
        // end out), 2026-12-11
        const bool approach = c.task.kind == TaskKind::Object || c.task.kind == TaskKind::Bin || bin_view;
        if (c.task.kind == TaskKind::Object) {
          targets_->set_active_object(c.task.target_id);
          update_grid();   // the camera layer leaves the target out from now on
        }
        const double len = planner_->path_length();
        targets_->set_last_path(planner_->path());
        came_in_.clear();
        {
          const auto & ps = planner_->path().poses;
          for (size_t i = 0; i < ps.size(); ++i) {   // heading of travel (planner poses may carry none)
            const auto & a = ps[i].pose.position;
            double yaw = yaw_of(ps[i].pose.orientation);
            if (i + 1 < ps.size()) {
              const auto & b = ps[i + 1].pose.position;
              if (std::hypot(b.x - a.x, b.y - a.y) > 1e-4) {
                yaw = std::atan2(b.y - a.y, b.x - a.x);
              }
            }
            came_in_.push_back(Pose2D{a.x, a.y, yaw});
          }
        }
        tracker_->start(id, planner_->path(), len, approach, planner_->pre_spin(), planner_->straight_tail());
        arm_deadline(Module::Track,
          std::max(timeouts_.track_min, timeouts_.track_factor * len / timeouts_.track_speed));
      }
      break;

    case MissionState::PICK:
      targets_->set_active_object(c.task.target_id);
      update_grid();   // the camera layer leaves the target out from now on
      pick_->start(id, c.task.target_id);
      arm_deadline(Module::Pick, timeouts_.pick);
      break;

    case MissionState::PLACE:
      if (c.dropping) {  // X1, X4: (back up,) turn around, put the held object down behind
        put_down_behind(id);
      } else {
        // At the bin-front waypoint: straight in to the placing pose, place, and straight back out before the next
        // plan (rotate_back_out), so turns happen only outside the rotate padding.
        const auto rp = robot_->pose();
        const double in = rp ? targets_->bin_drive_in(*rp, c.task.target_id) : 0.0;
        const auto do_place = [this, id, bin = c.task.target_id]() {
            if (sm_->context().request_id != id || sm_->state() != MissionState::PLACE) {
              return;
            }
            place_->start(id, targets_->held_object(), bin);
            arm_deadline(Module::Place, timeouts_.place);
          };
        if (std::abs(in) > 0.01) {
          report_action("bin_drive_in", false, "straight %s %.2f m from the bin-front waypoint to place",
            in > 0.0 ? "in" : "back", std::abs(in));
          arm_deadline(Module::Place, timeouts_.place);
          tracker_->drive_straight(in, [this, id, do_place](bool ok, const std::string & why) {
              if (sm_->context().request_id != id || sm_->state() != MissionState::PLACE) {
                return;
              }
              if (!ok) {
                RCLCPP_WARN(get_logger(), "straight in to the bin: %s, place from here", why.c_str());
              }
              do_place();
            });
        } else {
          do_place();
        }
      }
      break;

    case MissionState::FAULT:
      cancel_all();  // stop the base and every request, also when the row did not ask for it
      start_recovery(id);
      arm_deadline(Module::Recovery, timeouts_.recovery);
      break;

    case MissionState::DONE:
      arm_->to_pose("drive", [this](bool ok, const std::string & why) {
          if (!ok) {
            RCLCPP_WARN(get_logger(), "DONE: arm to drive pose failed: %s", why.c_str());
          }
        });
      RCLCPP_INFO(get_logger(), "mission done: placed %d of %d, %zu objects found", c.objects_placed,
        c.objects_goal, targets_->objects_found());
      break;

    default:  // WAIT: nothing (G1, G3 cancelled the requests)
      break;
  }
}

// ---- arm in its travel pose before the base moves (issue #29) ----------------------------------------------------

void PlanningMaster::arm_to_travel_pose(uint64_t id, std::function<void()> next)
{
  const bool holding = sm_->context().holding;
  const auto & want = holding ? arm_->carry_pose() : arm_->drive_pose();
  static const char * const names[] = {"joint1", "joint2", "joint3", "joint4"};
  double off = 0.0;
  bool known = true;
  for (size_t i = 0; i < 4 && i < want.size(); ++i) {
    const auto q = robot_->joint(names[i]);
    if (!q) {
      known = false;
      break;
    }
    off = std::max(off, std::abs(*q - want[i]));
  }
  if (known && off <= arm_travel_tolerance_) {
    next();
    return;
  }
  const char * pose = holding ? "carry" : "drive";
  if (known) {
    report_action("arm_to_travel_pose", false, "arm %.2f rad off the %s pose: move it there before driving", off, pose);
  } else {
    report_action("arm_to_travel_pose", true, "arm joints unknown: send the %s pose before driving", pose);
  }
  arm_->to_pose(pose, [this, id, next, pose](bool ok, const std::string & why) {
      if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
        return;
      }
      if (!ok) {   // P8 (F90): FAULT entry sends the arm to this pose once more (start_recovery)
        Event e;
        e.type = EventType::Error;
        e.module = Module::Plan;
        e.request_id = id;
        e.detail = std::string("arm to the ") + pose + " pose before driving: " + why;
        post(e);
        return;
      }
      next();
    });
}

// ---- room to turn (turn_clearance.hpp, docs/mission-flow.md) ---------------------------------------------------

void PlanningMaster::make_room_to_turn(uint64_t id, std::function<void()> next)
{
  const auto r = robot_->pose();
  if (!turn_clearance_on_ || !r) {
    next();
    return;
  }
  const auto & c = sm_->context();
  const auto free = [this](const Pose2D & p) {return free_at(p);};
  auto tc = turn_clearance(*r, targets_->floor_objects(), c.task.kind == TaskKind::Object ? c.task.target_id : -1,
    sm_->may_put_down_to_turn(), free, turn_params_);
  if ((tc.move == ClearMove::Forward || tc.move == ClearMove::Backward) && clear_failed_at_ &&
    std::hypot(r->x - clear_failed_at_->x, r->y - clear_failed_at_->y) < 0.02 &&
    std::abs(std::remainder(r->yaw - clear_failed_at_->yaw, 2.0 * M_PI)) < 0.05)
  {
    tc.move = ClearMove::Blocked;  // refused from this very pose already: not again for every approach direction
  }
  const std::string what = "object " + std::to_string(tc.object_id) + " lies " +
    std::to_string(tc.object_distance).substr(0, 4) + " m away, within the turning circle";
  switch (tc.move) {
    case ClearMove::None:
      next();
      return;
    case ClearMove::Blocked:
      RCLCPP_WARN(get_logger(), "%s: no room to move straight, plan anyway (a turn here may sweep it)",
        what.c_str());
      next();
      return;
    case ClearMove::PutDown: {  // X4
        RCLCPP_INFO(get_logger(), "%s, no room ahead while holding: put the held object down behind", what.c_str());
        Event e;
        e.type = EventType::PlanResult;
        e.module = Module::Plan;
        e.request_id = id;
        e.put_down = true;
        e.detail = what + ", no room ahead";
        post(e);
        return;
      }
    default: {
        const double d = tc.move == ClearMove::Forward ? tc.distance : -tc.distance;
        report_action("clear_before_plan", false, "%s: drive %s %.2f m before planning", what.c_str(),
          clear_move_name(tc.move), tc.distance);
        arm_deadline(Module::Plan, timeouts_.clear_move);
        tracker_->drive_straight(d, [this, id, next, at = *r](bool ok, const std::string & why) {
            if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
              return;
            }
            if (!ok) {
              RCLCPP_WARN(get_logger(), "room to turn: %s, plan anyway", why.c_str());
              clear_failed_at_ = at;
            }
            next();
          });
      }
  }
}

// Turning on the spot only outside the rotate padding (2026-12-11): when the robot centre lies within rotate_padding of
// a wall, box or bin (at a bin-front waypoint, after placing, after a pick), the turn at the start of the next path
// sweeps it. How far to back straight up until the centre is out of the rotate padding (the footprint stays off the
// map on the way; poses still overlapping at the start are passed, as when backing out of the bin). 0 when it can turn
// here or no backing up of at most max_backward gets out.
double PlanningMaster::rotate_back_out() const
{
  const auto r = robot_->pose();
  if (!r || !grid_.has_map() || grid_.rotate_free(r->x, r->y)) {
    return 0.0;
  }
  const auto & tp = turn_params_;
  bool escaping = !free_at(*r);
  for (double d = tp.step; d <= tp.max_backward + 1e-9; d += tp.step) {
    const Pose2D q{r->x - d * std::cos(r->yaw), r->y - d * std::sin(r->yaw), r->yaw};
    if (!free_at(q)) {
      if (escaping) {
        continue;
      }
      return 0.0;
    }
    escaping = false;
    if (grid_.rotate_free(q.x, q.y)) {
      return d;
    }
  }
  return 0.0;
}

// The path driven last (came_in_), backward from the pose nearest the robot, up to the first pose outside the rotate
// padding (it can turn on the spot there), at most turn_clearance.max_backward long. Poses overlapping the map are
// passed only at the start. Nothing when the robot is not on that path (within 0.15 m) or no such pose is in reach.
std::optional<std::vector<Pose2D>> PlanningMaster::reverse_to_rotate_free() const
{
  const auto r = robot_->pose();
  if (!r || came_in_.size() < 2 || !grid_.has_map() || grid_.rotate_free(r->x, r->y)) {
    return std::nullopt;
  }
  size_t near = 0;
  double best = std::numeric_limits<double>::max();
  for (size_t i = 0; i < came_in_.size(); ++i) {
    const double d = std::hypot(came_in_[i].x - r->x, came_in_[i].y - r->y);
    if (d < best) {
      best = d;
      near = i;
    }
  }
  if (best > 0.15 || near == 0) {
    return std::nullopt;
  }
  std::vector<Pose2D> out;
  bool escaping = !free_at(*r);
  double length = 0.0;
  Pose2D prev = *r;
  for (size_t i = near; i-- > 0;) {
    const Pose2D & q = came_in_[i];
    length += std::hypot(q.x - prev.x, q.y - prev.y);
    if (length > turn_params_.max_backward + 1e-9) {
      return std::nullopt;
    }
    if (!free_at(q)) {
      if (!escaping) {
        return std::nullopt;
      }
    } else {
      escaping = false;
    }
    out.push_back(q);
    prev = q;
    if (!escaping && grid_.rotate_free(q.x, q.y)) {
      return out;
    }
  }
  return std::nullopt;
}

bool PlanningMaster::room_to_turn_on_map(uint64_t id)
{
  const auto along = planner_->collision_along();
  const auto r = robot_->pose();
  if (!turn_clearance_on_ || !along || *along > start_collision_ || !r || !replan_) {
    return false;
  }
  if (map_room_request_ != id) {
    map_room_request_ = id;
    map_room_moves_ = 0;
  }
  if (map_room_moves_ >= 2 || (clear_failed_at_ &&
    std::hypot(r->x - clear_failed_at_->x, r->y - clear_failed_at_->y) < 0.02 &&
    std::abs(std::remainder(r->yaw - clear_failed_at_->yaw, 2.0 * M_PI)) < 0.05))
  {
    return false;
  }
  const auto free = [this](const Pose2D & p) {return free_at(p);};
  auto tc = turn_room_on_map(*r, targets_->floor_objects(), free, turn_params_);
  if (tc.move == ClearMove::None && planner_->start_turn_blocked()) {
    // The half-turn samples (22.5 deg) find a way round, the planner's sweep (5 deg) to this path's heading does not.
    tc.move = ClearMove::Blocked;
  }
  if (tc.move == ClearMove::Blocked) {
    // No straight move gives room to turn (the pocket in front of a bin): back out the way it came in.
    if (const auto back = reverse_out(*r, came_in_, targets_->floor_objects(), free, turn_params_)) {
      ++map_room_moves_;
      nav_msgs::msg::Path path;
      path.header.frame_id = planner_->path().header.frame_id;
      path.header.stamp = now();
      for (const auto & q : *back) {
        geometry_msgs::msg::PoseStamped p;
        p.header = path.header;
        p.pose.position.x = q.x;
        p.pose.position.y = q.y;
        p.pose.orientation = quaternion_from_yaw(q.yaw);
        path.poses.push_back(p);
      }
      report_action("reverse_out", false, "path collides %.2f m along its start: no room to turn here, back out %zu "
        "poses the way it came in, then plan again", *along, back->size());
      arm_deadline(Module::Plan, timeouts_.clear_move);
      came_in_.clear();   // once: the next room check starts from where it backed out to
      tracker_->follow_reverse(path, [this, id, at = *r](bool ok, const std::string & why) {
          if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
            return;
          }
          if (!ok) {
            RCLCPP_WARN(get_logger(), "back out the way it came: %s, plan again from here", why.c_str());
            clear_failed_at_ = at;
          }
          replan_();
        });
      return true;
    }
  }
  if (tc.move != ClearMove::Forward && tc.move != ClearMove::Backward) {
    if (tc.move == ClearMove::Blocked) {
      report_action("straight_stuck_warn", true,
        "path collides %.2f m along its start and no straight move gives room to turn", *along);
    }
    return false;  // None: the robot can turn here, the collision is something else
  }
  ++map_room_moves_;
  report_action("straight_replan", false, "path collides %.2f m along its start: no room to turn here (wall or box), "
    "drive %s %.2f m and plan again", *along, clear_move_name(tc.move), tc.distance);
  arm_deadline(Module::Plan, timeouts_.clear_move);
  const double d = tc.move == ClearMove::Forward ? tc.distance : -tc.distance;
  tracker_->drive_straight(d, [this, id, at = *r](bool ok, const std::string & why) {
      if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
        return;
      }
      if (!ok) {
        RCLCPP_WARN(get_logger(), "room to turn on the map: %s, plan again from here", why.c_str());
        clear_failed_at_ = at;
      }
      replan_();
    });
  return true;
}

bool PlanningMaster::straight_approach_instead(uint64_t id)
{
  const auto & c = sm_->context();
  const auto along = planner_->collision_along();
  const auto r = robot_->pose();
  if (!turn_clearance_on_ || straight_max_length_ <= 0.0 || straight_request_ == id || !along ||
    *along <= start_collision_ || !r || (c.task.kind != TaskKind::Object && c.task.kind != TaskKind::Bin))
  {
    return false;
  }
  straight_request_ = id;
  const auto free = [this](const Pose2D & p) {return free_at(p);};
  const auto poses = straight_approach(*r, c.task.goal, planner_->config().approach_lead, targets_->floor_objects(),
    c.task.kind == TaskKind::Object ? c.task.target_id : -1, free, turn_params_, straight_max_length_);
  if (!poses) {
    return false;
  }
  report_action("straight_approach", false,
    "path collides %.2f m along (past its start): check a straight approach instead", *along);
  planner_->check_path(id, *poses);
  arm_deadline(Module::Plan, timeouts_.plan);
  return true;
}

void PlanningMaster::put_down_behind(uint64_t id)
{
  double back = 0.0;
  const auto r = robot_->pose();
  if (turn_clearance_on_ && r) {
    const auto free = [this](const Pose2D & p) {return free_at(p);};
    if (const auto b = put_down_backup(*r, targets_->floor_objects(), free, turn_params_)) {
      back = *b;
    } else {
      RCLCPP_WARN(get_logger(), "put-down: no room to back up for the turn, turn where the robot stands");
    }
  }
  arm_deadline(Module::Place, timeouts_.place + timeouts_.turn + (back > 0.0 ? timeouts_.clear_move : 0.0));
  auto turn_and_drop = [this, id]() {
      tracker_->turn_around([this, id](bool ok, const std::string & why) {
          if (sm_->context().request_id != id || sm_->state() != MissionState::PLACE) {
            return;
          }
          if (!ok) {
            Event e;
            e.type = EventType::Error;
            e.module = Module::Place;
            e.request_id = id;
            e.detail = "turn around before the put-down: " + why;
            post(e);
            return;
          }
          place_->start_drop(id, targets_->held_object());
        });
    };
  if (back <= 0.0) {
    turn_and_drop();
    return;
  }
  report_action("putdown_backup", false,
    "put-down: back up %.2f m first, so the turn and the retreat keep clear of the objects", back);
  tracker_->drive_straight(-back, [this, id, turn_and_drop](bool ok, const std::string & why) {
      if (sm_->context().request_id != id || sm_->state() != MissionState::PLACE) {
        return;
      }
      if (!ok) {
        RCLCPP_WARN(get_logger(), "put-down: back up %s, turn where the robot stands", why.c_str());
      }
      turn_and_drop();
    });
}

// FAULT entry: arm to the carry pose if holding (keep the object), else to the drive pose.
void PlanningMaster::start_recovery(uint64_t request_id)
{
  const bool holding = sm_->context().holding;
  arm_->to_pose(holding ? "carry" : "drive",
    [this, request_id](bool ok, const std::string & why) {
      Event e;
      e.type = EventType::RecoveryResult;
      e.module = Module::Recovery;
      e.request_id = request_id;
      e.success = ok;
      e.detail = why;
      post(e);
    });
}

// ---- time limits and the gripper while carrying ---------------------------------------------------------

void PlanningMaster::arm_deadline(Module m, double seconds)
{
  if (seconds <= 0.0) {   // 0 = no limit (no timeouts for now)
    deadline_armed_ = false;
    return;
  }
  deadline_armed_ = true;
  deadline_ = now() + rclcpp::Duration::from_seconds(seconds);
  deadline_module_ = m;
  deadline_request_ = sm_->context().request_id;
}

void PlanningMaster::check_deadline()
{
  if (!deadline_armed_ || now() < deadline_) {
    return;
  }
  deadline_armed_ = false;
  if (deadline_request_ != sm_->context().request_id) {
    return;
  }
  RCLCPP_WARN(get_logger(), "%s timeout in %s", module_name(deadline_module_), mission_state_name(sm_->state()));
  cancel_all();  // "<module>.timeout: request cancelled" (9.2.1)
  Event e;
  e.type = EventType::Timeout;
  e.module = deadline_module_;
  e.request_id = deadline_request_;
  post(e);
}

void PlanningMaster::watch_grip()
{
  const auto s = sm_->state();
  const bool carrying = sm_->context().holding &&
    (s == MissionState::PATH_PLANNING || s == MissionState::PATH_TRACKING);
  if (!carrying || !robot_->gripper_empty()) {
    grip_empty_since_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
    grip_lost_sent_ = false;
    return;
  }
  if (grip_empty_since_.nanoseconds() == 0) {
    grip_empty_since_ = now();
  } else if (!grip_lost_sent_ && (now() - grip_empty_since_).seconds() >= grip_lost_time_) {
    grip_lost_sent_ = true;
    Event e;
    e.type = EventType::GripLost;
    post(e);
  }
}

void PlanningMaster::cancel_all()
{
  deadline_armed_ = false;
  planner_->cancel();
  tracker_->cancel();
  search_->cancel();
  pick_->cancel();
  place_->cancel();
  arm_->cancel();
  cancel_detect(drive_detect_token_);
  drive_detect_busy_ = false;
}

// ---- state line (9.5) and /mission/state ------------------------------------------------------------------

void PlanningMaster::report_action(const char * key, bool warn, const char * format, ...)
{
  char buf[512];
  va_list args;
  va_start(args, format);
  std::vsnprintf(buf, sizeof(buf), format, args);
  va_end(args);
  if (warn) {
    RCLCPP_WARN(get_logger(), "%s", buf);
  } else {
    RCLCPP_INFO(get_logger(), "%s", buf);
  }
  MissionEvent e;
  e.header.stamp = now();
  e.machine = MissionEvent::MACHINE_MISSION;
  e.from_state = sm_->state();
  e.to_state = e.from_state;
  e.reason = std::string("act/") + key + ": " + buf;
  e.state_line = state_line();
  event_pub_->publish(e);
}

std::string PlanningMaster::state_line() const
{
  const auto & c = sm_->context();
  const auto s = sm_->state();
  std::ostringstream o;
  o << "State: " << mission_state_name(s) << " | phase: " << phase_name(c.phase);
  const auto object_class = [this](int32_t id) {
      const auto ob = targets_->object(id);
      return ob ? ob->object_class : std::string("?");
    };
  switch (s) {
    case MissionState::WAIT:
      o << " | hw: " << hw_state_name(hw_state_);
      break;
    case MissionState::SEARCH:
      o << " | step: " << search_->step() << "/" << search_->total_steps();
      if (!search_->found().empty()) {
        o << " | found: " << join(search_->found(), ", ");
      }
      break;
    case MissionState::PATH_PLANNING:
    case MissionState::PATH_TRACKING:
      o << " | task: " << task_name(c.task.kind);
      if (c.task.kind == TaskKind::Object) {
        o << " | object: " << object_class(c.task.target_id);
      } else if (c.task.kind == TaskKind::Bin) {
        const auto b = targets_->bin(c.task.target_id);
        o << " | bin: " << (b ? b->bin_class : "?");
      }
      if (s == MissionState::PATH_TRACKING) {
        o << " | mode: " << mode_name(tracker_->mode());
      } else {
        o << " | attempt: " << static_cast<int>(c.task.attempt) + 1;
      }
      break;
    case MissionState::PICK:
      o << " | object: " << object_class(c.task.target_id) << " | attempt: "
        << static_cast<int>(c.grasp_attempts.count(c.task.target_id) ? c.grasp_attempts.at(c.task.target_id) : 0) + 1;
      break;
    case MissionState::PLACE: {
        const auto b = targets_->bin(c.task.target_id);
        o << " | object: " << object_class(targets_->held_object()) << " | bin: " << (b ? b->bin_class : "?");
        break;
      }
    case MissionState::FAULT:
      o << " | code: " << (c.fault.code.empty() ? "-" : c.fault.code) << " | in: " << mission_state_name(fault_in_);
      if (!c.recoverable) {
        o << " | not recoverable";
      }
      break;
    default:
      break;
  }
  o << " | placed: " << static_cast<int>(c.objects_placed) << "/" << static_cast<int>(c.objects_goal);
  return o.str();
}

void PlanningMaster::publish_state(bool force)
{
  const auto t = now();
  if (!force && last_state_pub_.nanoseconds() != 0 && (t - last_state_pub_).seconds() < 1.0 &&
    sm_->state() == last_published_state_)
  {
    return;
  }
  const auto & c = sm_->context();
  MissionState s;
  s.header.stamp = t;
  s.state = sm_->state();
  s.task_kind = static_cast<uint8_t>(c.task.kind);
  s.target_id = c.task.target_id;
  s.attempt = c.task.attempt;
  s.tracking_mode = tracker_->mode();
  s.phase = static_cast<uint8_t>(c.phase);
  s.objects_found = static_cast<uint8_t>(std::min<size_t>(targets_->objects_found(), 255));
  s.objects_placed = c.objects_placed;
  s.objects_goal = c.objects_goal;
  s.fault = c.fault;
  s.recoverable = c.recoverable;
  s.state_line = state_line();
  state_pub_->publish(s);
  last_state_pub_ = t;
  last_published_state_ = s.state;
}

// /mission/objects, /mission/bins: sent whenever the content changes (any status, class, pose, tag or check), compared
// without the header stamp, so a dashboard started late gets the last lists at once (transient local).
void PlanningMaster::publish_lists(bool force)
{
  logicat_interfaces::msg::FloorObjectArray objects;
  objects.header.frame_id = robot_->map_frame();
  objects.objects = targets_->all_objects();
  if (force || !(objects == last_objects_)) {
    last_objects_ = objects;
    objects.header.stamp = now();
    objects_pub_->publish(objects);
  }
  logicat_interfaces::msg::RecycleBinArray bins;
  bins.header.frame_id = robot_->map_frame();
  bins.bins = targets_->all_bins();
  bins.checked = targets_->bins_checked();
  if (force || !(bins == last_bins_)) {
    last_bins_ = bins;
    bins.header.stamp = now();
    bins_pub_->publish(bins);
  }
}

}  // namespace logicat_mission
