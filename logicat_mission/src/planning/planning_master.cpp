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
  limits.back_further = limit("limits.back_further", limits.back_further);
  limits.frontier_skips = limit("limits.frontier_skips", limits.frontier_skips);
  limits.bin_view_tries = limit("limits.bin_view_tries", limits.bin_view_tries);
  limits.bin_view_retries = limit("limits.bin_view_retries", limits.bin_view_retries);
  limits.place_retries = limit("limits.place_retries", limits.place_retries);
  limits.scan_at_stops = declare_parameter("search.scan_at_stops", false);
  limits.scan_at_start = declare_parameter("search.scan_at_start", false);
  limits.scan_at_frontiers = declare_parameter("search.scan_at_frontiers", false);
  arm_travel_tolerance_ = declare_parameter("arm.travel_tolerance", arm_travel_tolerance_);
  // Bin-front views (reading the tags) end like an approach: slow last part, 2 cm / 0.05 rad (issue #28). Off: the
  // normal end (heading within 0.25 rad), the tag may sit at the image edge.
  precise_bin_view_ = declare_parameter("path_tracker.precise_bin_view", precise_bin_view_);
  // In front of a bin only the one tag look, also on the S17 retry (its full scan swings the arm +-60 deg right at the
  // bin: 2026-12-12 a bin got pushed); other spots come from target_planner.bin_view_angles instead
  bin_front_tag_only_ = declare_parameter("search.bin_front_tag_only", bin_front_tag_only_);
  two_step_approach_ = declare_parameter("path_tracker.two_step_approach", two_step_approach_);
  target_lidar_ignore_ = declare_parameter("grid.target_lidar_ignore", target_lidar_ignore_);
  show_ignored_ = declare_parameter("grid.show_ignored", show_ignored_);   // target padding in cyan (RViz)
  pick_on_sight_ = has_parameter("search.pick_on_sight") ? get_parameter("search.pick_on_sight").as_bool() :
    declare_parameter("search.pick_on_sight", pick_on_sight_);
  bin_lidar_fit_ = declare_parameter("target_planner.bin_lidar_fit", bin_lidar_fit_);
  bin_half_depth_ = declare_parameter("target_planner.bin_half_depth", bin_half_depth_);
  blob_look_ = declare_parameter("search.lidar_blob_look", blob_look_);
  blob_max_size_ = declare_parameter("search.lidar_blob_max_size", blob_max_size_);
  pick_correct_max_ = static_cast<int>(declare_parameter("pick.correct_in_place", static_cast<int64_t>(pick_correct_max_)));
  pick_correct_max_offset_ = declare_parameter("pick.correct_max_offset", pick_correct_max_offset_);
  pick_correct_back_ = declare_parameter("pick.correct_back", pick_correct_back_);
  pick_after_correct_ = declare_parameter("pick.pick_after_correct", pick_after_correct_);
  pick_blind_back_ = declare_parameter("pick.blind_back", pick_blind_back_);
  detect_timeout_ = declare_parameter("perception.detect_timeout", detect_timeout_);
  target_keepout_ = declare_parameter("path_planner.target_keepout", target_keepout_);
  place_back_out_extra_ = declare_parameter("place.back_out_extra", place_back_out_extra_);
  edge_check_range_ = declare_parameter("search.edge_check_range", edge_check_range_);
  drive_relook_on_ = declare_parameter("search.drive_relook", drive_relook_on_);
  drive_relook_cooldown_ = declare_parameter("search.drive_relook_cooldown", drive_relook_cooldown_);
  edge_empty_radius_ = declare_parameter("search.edge_empty_radius", edge_empty_radius_);
  edge_forget_radius_ = declare_parameter("search.edge_forget_radius", edge_forget_radius_);
  edge_need_view_ = declare_parameter("search.edge_need_view", edge_need_view_);
  edge_view_margin_ = declare_parameter("search.edge_view_margin", edge_view_margin_);
  edge_view_range_ = declare_parameter("search.edge_view_range", edge_view_range_);
  blob_forget_radius_ = declare_parameter("search.lidar_blob_forget_radius", blob_forget_radius_);
  home_precise_ = declare_parameter("target_planner.home_precise", home_precise_);
  frontier_precise_ = declare_parameter("target_planner.frontier_precise", frontier_precise_);
  open_for_travel_ = declare_parameter("grip.open_for_travel", open_for_travel_);
  open_for_travel_from_ = declare_parameter("grip.open_for_travel_below", open_for_travel_from_);
  carry_seen_only_ = declare_parameter("grid.carry_seen_only", carry_seen_only_);
  carry_seen_margin_ = declare_parameter("grid.carry_seen_margin", carry_seen_margin_);
  carry_seen_fallback_ = declare_parameter("grid.carry_seen_fallback", carry_seen_fallback_);
  mark_driven_ = declare_parameter("grid.mark_driven", mark_driven_);
  carry_driven_fallback_ = declare_parameter("grid.carry_driven_fallback", carry_driven_fallback_);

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
  gp.persist_hits = static_cast<int>(declare_parameter("grid.lidar_persist_hits", static_cast<int64_t>(gp.persist_hits)));
  gp.persist_range = declare_parameter("grid.lidar_persist_range", gp.persist_range);
  gp.persist_clear_passes = static_cast<int>(declare_parameter("grid.lidar_persist_clear_passes",
    static_cast<int64_t>(gp.persist_clear_passes)));
  gp.scan_max_range = declare_parameter("grid.scan_max_range", gp.scan_max_range);
  grid_.set_params(gp);   // object_radius below, once target_planner has declared it
  RCLCPP_INFO(get_logger(), "grid %.3f m, drive padding %.3f m, rotate padding %.3f m (measure them), LiDAR cells "
    "cleared after %d passes", gp.resolution, gp.drive_padding, gp.rotate_padding, gp.clear_passes);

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
  planner_ = std::make_unique<PathPlanner>(*this, sink, *robot_, grid_);
  tracker_ = std::make_unique<PathTracker>(*this, sink, *robot_, grid_, *this);
  search_ = std::make_unique<Search>(*this, sink, *robot_, *arm_, *targets_, *this);
  coverage_ = std::make_unique<CoverageMap>(*this, *robot_);
  targets_->set_frontier_source(coverage_.get());
  // The approach pose stands right at the object or bin: the body there must not cover an obstacle cell (map, LiDAR,
  // other floor objects), the drive padding does not apply (the old check was the footprint on the map too).
  targets_->set_approach_check([this](const Pose2D & p) {
      if (!grid_.has_map()) {
        return coverage_->footprint_clear(p);
      }
      const auto & tp = turn_params_;
      return grid_.footprint_clear(p, tp.footprint_back, tp.footprint_front, tp.footprint_half_width,
        get_parameter("coverage.clear_margin").as_double(), true);
    }, planner_->config().approach_lead);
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
  {
    const double min_area = declare_parameter("search.skip_seen_min_area", 0.0);
    const double cam_ahead = declare_parameter("search.skip_seen_camera_ahead", 0.10);
    if (min_area > 0.0) {
      search_->set_step_filter([this, cam_ahead](double j1, bool high) {
          const auto r = robot_->pose();
          if (high && (!coverage_ || !coverage_->has_view(ViewPolygon::High))) {
            return -1.0;   // raised look without a measured polygon: kept
          }
          if (!r || !coverage_ || !coverage_->has_map()) {
            return 1.0;
          }
          // camera ground point: joint1 axis (0.08 m behind base_link) + cam_ahead along the arm turned by joint1
          const double h = r->yaw + j1;
          const double x = r->x - 0.08 * std::cos(r->yaw) + cam_ahead * std::cos(h);
          const double y = r->y - 0.08 * std::sin(r->yaw) + cam_ahead * std::sin(h);
          return coverage_->unseen_in_view(x, y, h, high ? ViewPolygon::High : ViewPolygon::Observe);
        }, min_area);
    }
  }
  search_->set_high_view(coverage_->has_view(ViewPolygon::High));
  search_->set_view_callback([this](const geometry_msgs::msg::TransformStamped & tf, ViewKind v) {
      coverage_->clear_view();   // set again by add_view below; otherwise check_unseen would use an older view
      if (v == ViewKind::High) {
        coverage_->add_view(tf, ViewPolygon::High);
        mark_edge_viewed();
        return;
      }
      if (v != ViewKind::Drive) {
        coverage_->add_view(tf, false);
        mark_edge_viewed();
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
  // search.map_wall_margin: sightings this close to a map wall are its foot (search and the pick check)
  const double map_wall_margin = declare_parameter("search.map_wall_margin", 0.05);
  if (map_wall_margin > 0.0) {
    search_->set_map_wall_check([this, map_wall_margin](double x, double y) {
        return grid_.map_near(x, y, map_wall_margin);
      });
  }
  pick_->set_bin_zone([this](double x, double y) {return search_->in_bin_zone(x, y) || search_->at_map_wall(x, y);});
  place_ = std::make_unique<Place>(*this, sink, *robot_, *arm_, *targets_, *this);

  // Room to turn (turn_clearance.hpp): the footprint (coverage.footprint_*) on the map + LiDAR layers, the object ring of the
  // obstacle cloud, the put-down point and the retreat after it.
  auto & tp = turn_params_;
  turn_clearance_on_ = declare_parameter("turn_clearance.enabled", turn_clearance_on_);
  turn_only_in_padding_ = declare_parameter("turn_clearance.only_in_padding", turn_only_in_padding_);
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
  tp.put_down_last = declare_parameter("turn_clearance.put_down_last", tp.put_down_last);
  tp.straight_if_shorter = declare_parameter("turn_clearance.straight_if_shorter", tp.straight_if_shorter);
  tp.count_target = declare_parameter("turn_clearance.count_target", tp.count_target);
  put_down_after_failures_ = static_cast<int>(declare_parameter("turn_clearance.put_down_after_failures",
    static_cast<int64_t>(put_down_after_failures_)));
  tp.drop_ahead = get_parameter("place.floor_x").as_double();
  tp.retreat = tracker_->config().retreat_distance;
  targets_->set_approach_footprint(tp);
  planner_->set_footprint(tp.footprint_back, tp.footprint_front, tp.footprint_half_width);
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
  if (drive_detect_period_ <= 0.0 || drive_detect_busy_ || relooking_ || sm_->state() != MissionState::PATH_TRACKING ||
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
        const auto & c = sm_->context();
        const uint64_t id = c.request_id;
        // every empty-handed drive except the approach to an object (its target is cut near the end): stop and look
        // at an object cut by the image border (user 2026-12-13 16:5x: a bottle cut on the way to a bin was passed;
        // was frontier trips only, CHANGES 102)
        if (drive_relook_on_ && !relooking_ && sm_->state() == MissionState::PATH_TRACKING && !c.holding &&
          c.task.kind != TaskKind::Object && relook_request_ != id &&
          (last_relook_.nanoseconds() == 0 || (now() - last_relook_).seconds() >= drive_relook_cooldown_))
        {
          if (const auto rq = search_->drive_relook(*r.result)) {
            relooking_ = true;
            relook_request_ = id;
            last_relook_ = now();
            tracker_->cancel();
            arm_deadline(Module::Track, 60.0);
            RCLCPP_INFO(get_logger(), "drive: object cut by the image border: stop and look again with the arm");
            search_->start_relook(id, rq->first, rq->second, [this, id]() {
                relooking_ = false;
                if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_TRACKING) {
                  return;
                }
                Event e;   // replan from here: what was recorded is an obstacle now (or the target, K16 / P9)
                e.type = EventType::TrackResult;
                e.module = Module::Track;
                e.request_id = id;
                e.track = TrackOutcome::PathBlocked;
                e.detail = "looked again on the way";
                post(e);
              });
          }
        }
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
  send_detect(token, g, done, error);
  return token;
}

// perception.detect_timeout: a goal with no answer in this time is sent again under the same token (user 2026-12-13
// 16:4x: one detect request never reached detect_server and the scan waited for ever)
void PlanningMaster::send_detect(uint64_t token, const Detect::Goal & g, DetectDone done, ErrorFn error)
{
  if (detect_timeout_ > 0.0) {
    after(detect_timeout_, [this, token, g, done, error]() {
        if (token != detect_owner_) {
          return;   // answered, cancelled or replaced
        }
        RCLCPP_WARN(get_logger(), "detect: no answer in %.1f s, sent again", detect_timeout_);
        detect_call_->cancel();
        send_detect(token, g, done, error);
      });
  }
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
  record_driven();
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
  // The target itself is no obstacle to its approach, also where the LiDAR sees it (a standing bottle, 2026-12-13)
  std::vector<std::pair<double, double>> ignore;
  if (const auto t = targets_->active_xy()) {
    ignore.push_back(*t);
  }
  grid_.set_lidar_ignore(ignore, target_lidar_ignore_);
  grid_.set_ignored(show_ignored_ ? ignore : std::vector<std::pair<double, double>>{});
  // ...but only on its straight approach: the way there keeps out of its drive padding (path_planner.target_keepout,
  // m added to the drive padding; < 0 = off; user 2026-12-13 18:2x: crossed a lying carton to reach its far end)
  if (planner_) {
    planner_->set_keepout(target_keepout_ >= 0.0 ? targets_->active_xy() : std::nullopt,
      grid_.drive_padding() + std::max(0.0, target_keepout_));
  }
  const bool driven_only = carry_driven_fallback_ && sm_->context().task.kind == TaskKind::Bin &&
    carry_driven_id_ == sm_->context().request_id;
  grid_.set_driven_only(driven_only);
  if (carry_seen_active() && !driven_only) {
    grid_.set_unseen([this](double x, double y) {return coverage_->unseen_floor(x, y);}, carry_seen_margin_);
  } else {
    grid_.set_unseen({}, 0.0);
  }
  grid_.update();
}

void PlanningMaster::record_driven()
{
  if (!mark_driven_ || !grid_.has_map()) {
    return;
  }
  const auto r = robot_->pose();
  if (!r) {
    return;
  }
  if (last_driven_ && std::hypot(r->x - last_driven_->x, r->y - last_driven_->y) < 0.02 &&
    std::abs(std::remainder(r->yaw - last_driven_->yaw, 2.0 * M_PI)) < 0.1)
  {
    return;
  }
  last_driven_ = *r;
  const auto & tp = turn_params_;
  grid_.mark_driven(*r, tp.footprint_back, tp.footprint_front, tp.footprint_half_width);
  if (coverage_ && coverage_->has_map()) {
    coverage_->mark_footprint(*r);   // nothing lies where the robot stands
  }
}

bool PlanningMaster::carry_seen_active() const
{
  const auto & c = sm_->context();
  return carry_seen_only_ && coverage_ && coverage_->has_map() && c.task.kind == TaskKind::Bin &&
         carry_seen_off_id_ != c.request_id;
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
  watch_bin_tag();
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
    if (e.type == EventType::PlanResult && e.module == Module::Plan && !e.put_down &&
      !(e.path_found && e.footprint_ok) && e.request_id == sm_->context().request_id &&
      sm_->state() == MissionState::PATH_PLANNING && carry_seen_active() && carry_seen_fallback_ && turn_goal_ &&
      !carry_driven_fallback_)
    {
      carry_seen_off_id_ = e.request_id;   // over explored floor only failed: the whole floor for this request
      RCLCPP_WARN(get_logger(), "carry: no path over explored floor only (%s): plan again over all of it",
        e.path_found ? "footprint" : "no path");
      update_grid();
      planner_->start(e.request_id, *turn_goal_, true);
      arm_deadline(Module::Plan, timeouts_.plan);
      continue;
    }
    if (e.type == EventType::PlanResult && e.module == Module::Plan && !e.put_down &&
      !(e.path_found && e.footprint_ok) && e.request_id == sm_->context().request_id &&
      sm_->state() == MissionState::PATH_PLANNING && carry_driven_fallback_ && mark_driven_ &&
      sm_->context().task.kind == TaskKind::Bin && carry_driven_id_ != e.request_id && turn_goal_)
    {
      carry_driven_id_ = e.request_id;   // explored floor failed: the way it already drove, for this request
      RCLCPP_WARN(get_logger(), "carry: no path over explored floor (%s): plan again on the way it already drove",
        e.path_found ? "footprint" : "no path");
      update_grid();
      planner_->start(e.request_id, *turn_goal_, true);
      arm_deadline(Module::Plan, timeouts_.plan);
      continue;
    }
    if (e.type == EventType::PickResult && e.module == Module::Pick && e.stage == CheckStage::Check &&
      e.reason == CheckReason::NotInReach && e.request_id == sm_->context().request_id &&
      sm_->state() == MissionState::PICK && correct_in_place(e.request_id))
    {
      continue;   // turning / driving to the reach point, then the pick check again
    }
    if (e.type == EventType::PickResult && e.module == Module::Pick && e.stage == CheckStage::Execute &&
      !e.success && (e.fault.code == FaultCode::F20_CANNOT_GRASP || e.fault.code == FaultCode::F21_GRASP_MISSED) &&
      e.request_id == sm_->context().request_id && sm_->state() == MissionState::PICK && pick_->last_was_blind() &&
      recheck_after_blind(e.request_id))
    {
      continue;   // backing off, then the pick check again with the depth camera
    }
    if (e.type == EventType::PlanResult && e.module == Module::Plan && !e.put_down &&
      e.request_id == sm_->context().request_id && sm_->context().holding)
    {
      carry_plan_failures_ = (e.path_found && e.footprint_ok) ? 0 : carry_plan_failures_ + 1;
    }
    if (!sm_->context().holding) {
      carry_plan_failures_ = 0;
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
    look_at_lidar_blobs();
    check_edge_candidates();
    fit_bins_to_lidar();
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
    {
      const auto mode = t.row == "K1" ? ScanMode::Narrow :
        c.task.target_id >= kBinCheck && t.row == "K4" && (!c.bin_view_wide || bin_front_tag_only_) ?
        ScanMode::TagOnly : ScanMode::Full;
      double joint1 = 0.0;   // a bin beside the robot (side stop): turn the arm to it, not the base
      if (mode == ScanMode::TagOnly) {
        if (const auto r = robot_->pose()) {
          if (const auto a = targets_->bin_look_joint1(c.task.target_id - kBinCheck, *r)) {
            joint1 = *a;
            RCLCPP_INFO(get_logger(), "bin %d tag look: arm joint1 %.0f deg to the bin", c.task.target_id - kBinCheck,
              joint1 * 180.0 / M_PI);
          }
        }
      }
      // A frontier scan looks for bins only while a tag is unread: search_bins stays set from the bin fronts and added
      // three bin-look steps to every frontier scan (2026-12-13)
      const bool frontier = c.task.kind == TaskKind::SearchViewpoint && c.task.target_id < 0;
      const bool bins = !targets_->bins_confirmed() || (c.search_bins && !frontier);
      search_->start(id, bins, mode, joint1);
    }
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
        // With the arm turned to the bin (aim_arm_at_bins) a bin-front stop has no heading to reach: no turn there
        const bool aimed_bin_look = c.task.kind == TaskKind::SearchViewpoint && c.task.target_id >= kBinCheck &&
          targets_->aim_arm_at_bins();
        if (turn_clearance_on_ && !aimed_bin_look &&
          (c.task.kind == TaskKind::SearchViewpoint || c.task.kind == TaskKind::Home))
        {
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
        turn_goal_ = plan_goal;
        auto plan = [this, id, g = plan_goal]() {
            if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
              return;
            }
            const auto & task = sm_->context().task;
            // bin-front waypoints: straight in only when the robot itself has to face the bin (no aim_arm_at_bins:
            // with the arm turned to it, any way there will do, user 2026-12-13)
            const bool bin_front = task.kind == TaskKind::SearchViewpoint && task.target_id >= kBinCheck &&
              !targets_->aim_arm_at_bins();
            // straight in at the end: objects, bins and the bin-front waypoints (they stand inside the bin's padding)
            // home_precise: the way back to the start ends with the precise approach too (user 2026-12-13: NORMAL's
            // 0.25 m goal tolerance stopped it 0.30 m short of the start)
            const bool straight = task.kind == TaskKind::Object || task.kind == TaskKind::Bin || bin_front ||
              (task.kind == TaskKind::Home && home_precise_);
            if (task.kind == TaskKind::Object) {
              // lying object along its long axis: the candidate path farthest from obstacles (goal_candidates)
              auto goals = targets_->goal_candidates(task);
              if (goals.size() > 1) {
                planner_->start_best(id, goals, straight);
                arm_deadline(Module::Plan, timeouts_.plan);
                return;
              }
            }
            planner_->start(id, g, straight);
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
            // P11: every approach direction failed from here: back out further along the way in, then plan again.
            if (sm_->context().back_further) {
              sm_->context().back_further = false;
              const auto back = reverse_further();
              if (!back.empty()) {
                report_action("back_further", false, "no path from here: back out further along the way in (%zu poses) "
                  "and plan again", back.size());
                arm_deadline(Module::Plan, timeouts_.clear_move);
                tracker_->follow_reverse(to_path(back), [this, id, unstick_then_plan](bool ok, const std::string & why) {
                    if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
                      return;
                    }
                    if (!ok) {
                      RCLCPP_WARN(get_logger(), "back out further along the way in: %s", why.c_str());
                    }
                    make_room_to_turn(id, unstick_then_plan);
                  });
                return;
              }
              if (const double d = straight_back_further(); d > 0.0) {
                report_action("back_further", false, "no path from here and no way in to follow: back up %.2f m and "
                  "plan again", d);
                arm_deadline(Module::Plan, timeouts_.clear_move);
                tracker_->drive_straight(-d, [this, id, unstick_then_plan](bool ok, const std::string & why) {
                    if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
                      return;
                    }
                    if (!ok) {
                      RCLCPP_WARN(get_logger(), "back up further: %s", why.c_str());
                    }
                    make_room_to_turn(id, unstick_then_plan);
                  });
                return;
              }
              report_action("back_further", true, "no path from here and no room to back up: plan again from here");
            }
            // Just placed at a bin: straight back out first (place.back_out_extra), no turn at the bin
            if (pending_bin_back_ > 0.01) {
              const double d = pending_bin_back_;
              pending_bin_back_ = 0.0;
              report_action("bin_back_out", false, "placed: straight back %.2f m from the bin, then turn", d);
              arm_deadline(Module::Plan, timeouts_.clear_move);
              tracker_->drive_straight(-d, [this, id, unstick_then_plan](bool ok, const std::string & why) {
                  if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
                    return;
                  }
                  if (!ok) {
                    RCLCPP_WARN(get_logger(), "back out from the bin: %s", why.c_str());
                  }
                  make_room_to_turn(id, unstick_then_plan);
                });
              return;
            }
            // Inside the rotate padding: back out along the path it came by (REVERSE, Pure Pursuit) until it can turn on
            // the spot, then turn (user 2026-12-11). No such path: straight back as before.
            auto back = reverse_to_rotate_free();
            if (back && turn_params_.straight_if_shorter) {
              double along = 0.0;
              if (const auto r = robot_->pose()) {
                Pose2D prev = *r;
                for (const auto & q : *back) {
                  along += std::hypot(q.x - prev.x, q.y - prev.y);
                  prev = q;
                }
              }
              const double straight = rotate_back_out();
              if (straight > 0.0 && straight < along) {
                RCLCPP_INFO(get_logger(), "out of the rotate padding: straight back %.2f m instead of %.2f m along the way "
                  "it came", straight, along);
                back.reset();   // the straight back-up below
              }
            }
            if (back) {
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
        const bool bin_view = c.task.kind == TaskKind::SearchViewpoint && c.task.target_id >= kBinCheck &&
          !targets_->aim_arm_at_bins();   // aimed arm: a plain stop, no heading checked at the end
        // bin-front waypoints too: they stand inside the bin's padding (the tracker's re-check leaves the APPROACH
        // end out), 2026-12-11
        // home_precise: precise end (0.02 m, last heading) on the way back to the start too (07:49 it stopped 0.19 m short
        // with NORMAL's 0.25 m tolerance; the planner flag alone did not set it)
        // frontier_precise: frontier goals too (user 2026-12-13 16:3x: drive to the end of the path, then scan; NORMAL's
        // 0.25 m tolerance ended a 0.45 m path after 1.7 s)
        const bool approach = c.task.kind == TaskKind::Object || c.task.kind == TaskKind::Bin || bin_view ||
          (c.task.kind == TaskKind::Home && home_precise_) ||
          (c.task.kind == TaskKind::SearchViewpoint && c.task.target_id < 0 && frontier_precise_);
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
        // Two-step approach to an object (user 2026-12-13): Pure Pursuit does not end exactly on the approach line
        // (the long axis of a lying object). Follow the path to the start of the straight part with the heading
        // checked, then drive the rest STRAIGHT, then PICK.
        const auto & full = planner_->path();
        const size_t sf = planner_->straight_from();
        // Lying objects only (user 2026-12-13): a standing one has no long axis, one path to reach_x will do.
        const auto obj = c.task.kind == TaskKind::Object ? targets_->object(c.task.target_id) : std::nullopt;
        const bool lying = obj && obj->posture == FloorObject::POSTURE_LYING;
        if (two_step_approach_ && lying && sf + 1 < full.poses.size()) {
          nav_msgs::msg::Path head = full;
          head.poses.resize(sf + 1);
          const auto & a = full.poses[sf].pose.position;
          const auto & b = full.poses.back().pose.position;
          tracker_->start(id, head, len, true, std::hypot(b.x - a.x, b.y - a.y));
        } else {
          tracker_->start(id, full, len, approach);
        }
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
        if (place_back_out_extra_ >= 0.0) {
          pending_bin_back_ = std::max(in, 0.0) + place_back_out_extra_;
        }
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

void PlanningMaster::arm_to_travel_pose(uint64_t id, std::function<void()> next_in)
{
  const bool holding = sm_->context().holding;
  // grip.open_for_travel (user 2026-12-13): not holding -> the gripper fully open before the base moves, so it does
  // not drive with closed jaws (it grabbed things on the way). Once per open: skipped while it reads open.
  auto next = next_in;
  const auto g = robot_->gripper();
  if (open_for_travel_ && !holding && (!g || *g < open_for_travel_from_)) {
    next = [this, id, next_in]() {
        report_action("open_for_travel", false, "gripper not open: open it before driving");
        arm_->grip(true, [this, id, next_in](bool ok, const std::string & why) {
            if (sm_->context().request_id != id || sm_->state() != MissionState::PATH_PLANNING) {
              return;
            }
            if (!ok) {
              RCLCPP_WARN(get_logger(), "gripper open before driving failed (%s): drive anyway", why.c_str());
            }
            next_in();
          });
      };
  }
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

bool PlanningMaster::may_put_down_now() const
{
  // turn_clearance.put_down_after_failures (0 = no limit): carrying, the put-down is allowed only after that many plans
  // in a row to the bin found no path (user 2026-12-13)
  return sm_->may_put_down_to_turn() &&
         (put_down_after_failures_ <= 0 || carry_plan_failures_ >= put_down_after_failures_);
}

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
    may_put_down_now(), free, turn_params_);
  if ((tc.move == ClearMove::Forward || tc.move == ClearMove::Backward) && clear_failed_at_ &&
    std::hypot(r->x - clear_failed_at_->x, r->y - clear_failed_at_->y) < 0.02 &&
    std::abs(std::remainder(r->yaw - clear_failed_at_->yaw, 2.0 * M_PI)) < 0.05)
  {
    tc.move = ClearMove::Blocked;  // refused from this very pose already: not again for every approach direction
  }
  const std::string what = "object " + std::to_string(tc.object_id) + " lies " +
    std::to_string(tc.object_distance).substr(0, 4) + " m away, within the turning circle";
  // turn_clearance.only_in_padding: move straight only when the robot stands in the rotate padding (the planned path
  // and the turn at its start keep to the paddings otherwise; user 2026-12-13 16:5x: it backed up 0.06-0.13 m before
  // every plan with object 2 at 0.31 m, outside the 0.28 m rotate padding)
  if ((tc.move == ClearMove::Forward || tc.move == ClearMove::Backward) && turn_only_in_padding_ && grid_.has_map() &&
    grid_.rotate_free(r->x, r->y))
  {
    RCLCPP_INFO(get_logger(), "%s, but outside its rotate padding: plan from here", what.c_str());
    next();
    return;
  }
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
  if (!r || !grid_.has_map() || turn_free_at(*r)) {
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
    if (turn_free_at(q)) {
      return d;
    }
  }
  return 0.0;
}

// The path driven last (came_in_), backward from the pose nearest the robot, up to the first pose outside the rotate
// padding (it can turn on the spot there), at most turn_clearance.max_backward long. Poses overlapping the map are
// passed only at the start. Nothing when the robot is not on that path (within 0.15 m) or no such pose is in reach.
bool PlanningMaster::can_turn_here(const Pose2D & at) const
{
  if (!turn_goal_ || !grid_.has_map() || targets_->near_side_stop(at, 0.45)) {
    return false;   // in a bin pocket (side stop): never turn there on the footprint check, back out the lane
  }
  const auto r = plan_astar(grid_, at, *turn_goal_, planner_->config().astar);
  if (!r.found || r.poses.size() < 2) {
    return false;   // no path from here: the old rule (back out of the rotate padding)
  }
  // heading the path leaves in: toward its pose turn_look m out (the tracker turns there first)
  constexpr double turn_look = 0.15;
  const Pose2D * ahead = &r.poses.back();
  for (const auto & q : r.poses) {
    if (std::hypot(q.x - at.x, q.y - at.y) >= turn_look) {
      ahead = &q;
      break;
    }
  }
  const double dx = ahead->x - at.x;
  const double dy = ahead->y - at.y;
  if (std::hypot(dx, dy) < 1e-3) {
    return false;
  }
  const double turn = std::remainder(std::atan2(dy, dx) - at.yaw, 2.0 * M_PI);
  const auto objects = targets_->floor_objects();
  const auto & c = sm_->context();
  const int32_t skip = c.task.kind == TaskKind::Object ? c.task.target_id : c.held_object_id;
  const int n = std::max(1, static_cast<int>(std::ceil(std::abs(turn) / (5.0 * M_PI / 180.0))));
  for (int i = 1; i <= n; ++i) {
    const Pose2D q{at.x, at.y, at.yaw + turn * i / n};
    if (!free_at(q)) {
      return false;
    }
    for (const auto & o : objects) {
      if (o.id != skip && footprint_touches(q, o, turn_params_)) {
        return false;
      }
    }
  }
  return true;
}

std::optional<std::vector<Pose2D>> PlanningMaster::reverse_to_rotate_free() const
{
  const auto r = robot_->pose();
  if (!r || came_in_.size() < 2 || !grid_.has_map() || turn_free_at(*r)) {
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
    if (!escaping && turn_free_at(q)) {
      return out;
    }
  }
  return std::nullopt;
}

// P11: the path driven last (came_in_), backward from the pose nearest the robot, up to its start or
// turn_clearance.max_backward long, whichever comes first (not only until it can turn: every path from where
// reverse_to_rotate_free stopped failed). Poses overlapping the map are passed only at the start; it stops before the
// first one after that. Empty when the robot is not on that path (within 0.15 m).
std::vector<Pose2D> PlanningMaster::reverse_further() const
{
  std::vector<Pose2D> out;
  const auto r = robot_->pose();
  if (!r || came_in_.size() < 2 || !grid_.has_map()) {
    return out;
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
    return out;
  }
  bool escaping = !free_at(*r);
  double length = 0.0;
  Pose2D prev = *r;
  for (size_t i = near; i-- > 0;) {
    const Pose2D & q = came_in_[i];
    length += std::hypot(q.x - prev.x, q.y - prev.y);
    if (length > turn_params_.max_backward + 1e-9) {
      break;
    }
    if (!free_at(q)) {
      if (!escaping) {
        break;
      }
    } else {
      escaping = false;
    }
    out.push_back(q);
    prev = q;
  }
  if (escaping) {   // never got out of the overlap: backing along it does not help
    out.clear();
  }
  return out;
}

nav_msgs::msg::Path PlanningMaster::to_path(const std::vector<Pose2D> & poses)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = robot_->map_frame();
  path.header.stamp = now();
  for (const auto & q : poses) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = q.x;
    ps.pose.position.y = q.y;
    ps.pose.orientation = quaternion_from_yaw(q.yaw);
    path.poses.push_back(ps);
  }
  return path;
}

// P11 without a way in to follow: straight back, as far as the footprint stays free, at most max_backward.
double PlanningMaster::straight_back_further() const
{
  const auto r = robot_->pose();
  if (!r || !grid_.has_map()) {
    return 0.0;
  }
  const auto & tp = turn_params_;
  bool escaping = !free_at(*r);
  double last = 0.0;
  for (double d = tp.step; d <= tp.max_backward + 1e-9; d += tp.step) {
    const Pose2D q{r->x - d * std::cos(r->yaw), r->y - d * std::sin(r->yaw), r->yaw};
    if (!free_at(q)) {
      if (escaping) {
        continue;
      }
      break;
    }
    escaping = false;
    last = d;
  }
  return last;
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
  const auto tc = turn_room_on_map(*r, targets_->floor_objects(), free, turn_params_);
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

void PlanningMaster::watch_bin_tag()
{
  const auto & c = sm_->context();
  if (pick_on_sight_ && sm_->state() == MissionState::PATH_TRACKING && c.task.kind == TaskKind::SearchViewpoint &&
    c.task.target_id < 0 && bin_seen_sent_ != c.request_id && !c.holding && targets_->has_pickable_object())
  {
    bin_seen_sent_ = c.request_id;
    RCLCPP_INFO(get_logger(), "object recorded on the way to a frontier: stop and pick it");
    Event e;
    e.type = EventType::TrackResult;
    e.module = Module::Track;
    e.request_id = c.request_id;
    e.track = TrackOutcome::TargetSeen;
    post(e);
    return;
  }
  if (sm_->state() != MissionState::PATH_TRACKING || c.task.kind != TaskKind::SearchViewpoint ||
    c.task.target_id < kBinCheck || bin_seen_sent_ == c.request_id ||
    !targets_->bin_material_known(c.task.target_id - kBinCheck))
  {
    return;
  }
  bin_seen_sent_ = c.request_id;
  RCLCPP_INFO(get_logger(), "bin %d: tag read on the way to its front, stop there", c.task.target_id - kBinCheck);
  Event e;
  e.type = EventType::TrackResult;
  e.module = Module::Track;
  e.request_id = c.request_id;
  e.track = TrackOutcome::TargetSeen;
  post(e);
}

bool PlanningMaster::correct_in_place(uint64_t id)
{
  const int32_t obj = sm_->context().task.target_id;
  if (pick_correct_max_ <= 0 || pick_corrections_[obj] >= pick_correct_max_) {
    return false;
  }
  if (has_parameter("target_planner.reach_x")) {
    pick_reach_x_ = get_parameter("target_planner.reach_x").as_double();
  }
  const auto [bx, by] = pick_->last_offset();
  const double r = std::hypot(bx, by);
  if (std::hypot(bx - pick_reach_x_, by) > pick_correct_max_offset_ || r < 0.05) {
    return false;
  }
  ++pick_corrections_[obj];
  // pick.correct_back: a turn is made this far back from the object (straight back first), never on the spot next to
  // it (user 2026-12-13); then straight in to reach_x
  const bool needs_turn = std::abs(std::atan2(by, bx)) >= 2.0 * M_PI / 180.0;
  const double back = needs_turn ? std::max(0.0, pick_correct_back_) : 0.0;
  const double turn = std::atan2(by, bx + back);
  const double ahead = std::hypot(bx + back, by) - pick_reach_x_;
  RCLCPP_INFO(get_logger(), "pick: object at x %.3f, y %.3f m: correct in place (turn %.0f deg, straight %+.3f m), "
    "%s (%d/%d)", bx, by, turn * 180.0 / M_PI, ahead, pick_after_correct_ ? "then pick" : "check again", pick_corrections_[obj], pick_correct_max_);
  arm_deadline(Module::Pick, timeouts_.pick);
  auto check_again = [this, id, obj]() {
      if (sm_->context().request_id != id || sm_->state() != MissionState::PICK) {
        return;
      }
      pick_after_correct_ ? pick_->start_without_check(id, obj) : pick_->start(id, obj);
    };
  auto drive = [this, id, ahead, check_again](bool, const std::string &) {
      if (sm_->context().request_id != id || sm_->state() != MissionState::PICK) {
        return;
      }
      if (std::abs(ahead) < 0.01) {
        check_again();
        return;
      }
      tracker_->drive_straight(ahead, [check_again](bool, const std::string &) {check_again();});
    };
  auto turn_then_drive = [this, id, turn, drive](bool, const std::string &) {
      if (sm_->context().request_id != id || sm_->state() != MissionState::PICK) {
        return;
      }
      if (std::abs(turn) < 2.0 * M_PI / 180.0) {
        drive(true, "");
      } else {
        tracker_->turn_by(turn, drive);
      }
    };
  if (back > 0.0) {
    RCLCPP_INFO(get_logger(), "pick: straight back %.2f m from the object before the turn", back);
    tracker_->drive_straight(-back, turn_then_drive);
  } else {
    turn_then_drive(true, "");
  }
  return true;
}

bool PlanningMaster::recheck_after_blind(uint64_t id)
{
  const int32_t obj = sm_->context().task.target_id;
  if (robot_->gripper_holds()) {
    return false;   // something is in the gripper after all: the state machine decides
  }
  RCLCPP_INFO(get_logger(), "pick: blind try on object %d failed: its long axis was wrong, straight back %.2f m and "
    "look again with the depth camera", obj, pick_blind_back_);
  arm_deadline(Module::Pick, timeouts_.pick);
  auto check_again = [this, id, obj](bool, const std::string &) {
      if (sm_->context().request_id != id || sm_->state() != MissionState::PICK) {
        return;
      }
      pick_->recheck_after_blind(id, obj);
    };
  if (pick_blind_back_ > 0.0) {
    tracker_->drive_straight(-pick_blind_back_, check_again);
  } else {
    check_again(true, "");
  }
  return true;
}

void PlanningMaster::fit_bins_to_lidar()
{
  if (!bin_lidar_fit_ || !grid_.has_map()) {
    return;
  }
  const auto & bins = targets_->all_bins();
  for (size_t i = 0; i < bins.size(); ++i) {
    const auto & b = bins[i];
    const auto & q = b.pose.pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double fx = std::cos(yaw);   // facing: from the room into the bin
    const double fy = std::sin(yaw);
    const double cx = b.pose.pose.position.x;
    const double cy = b.pose.pose.position.y;
    // the bin front the LiDAR keeps seeing (kept cells), within the bin's width and a little in front of it
    std::vector<double> along, across;
    for (const auto & [x, y] : grid_.lidar_points_near(cx, cy, 0.35, 5)) {
      const double s = (x - cx) * fx + (y - cy) * fy;      // < 0: toward the room
      const double a = -(x - cx) * fy + (y - cy) * fx;
      if (std::abs(a) <= 0.18 && s >= -bin_half_depth_ - 0.12 && s <= 0.0) {
        along.push_back(s);
        across.push_back(a);
      }
    }
    if (along.size() < 6) {
      continue;
    }
    std::sort(along.begin(), along.end());
    const double front = along[along.size() / 5];   // the front face (20th percentile toward the room)
    const auto [amin, amax] = std::minmax_element(across.begin(), across.end());
    const double width = *amax - *amin;
    const double shift_along = front + bin_half_depth_;
    const double shift_across = width >= 0.15 ? 0.5 * (*amin + *amax) : 0.0;   // whole front seen: centre it
    if (std::hypot(shift_along, shift_across) < 0.02 || std::hypot(shift_along, shift_across) > 0.15) {
      continue;
    }
    const double nx = cx + shift_along * fx - shift_across * fy;
    const double ny = cy + shift_along * fy + shift_across * fx;
    targets_->set_bin_centre(static_cast<int32_t>(i), nx, ny);
    RCLCPP_INFO(get_logger(), "bin %zu fitted to the LiDAR front (%zu cells, %.2f m wide): (%.2f, %.2f) -> (%.2f, %.2f)",
      i, along.size(), width, cx, cy, nx, ny);
  }
}

void PlanningMaster::look_at_lidar_blobs()
{
  if (!blob_look_ || !grid_.has_map() || !coverage_->has_map() || !targets_->bins_confirmed()) {
    return;   // after the bin tags: exploration is what looks at them
  }
  const auto objects = targets_->floor_objects();
  for (const auto & [x, y] : grid_.small_lidar_blobs(blob_max_size_, 2, 0.06)) {
    bool known = search_->in_bin_zone(x, y) || search_->rejected(x, y);
    for (const auto & o : objects) {
      known = known || std::hypot(o.x - x, o.y - y) < 0.15;
    }
    for (const auto & [bx, by] : blobs_looked_) {
      known = known || std::hypot(bx - x, by - y) < 0.15;
    }
    if (known) {
      continue;
    }
    blobs_looked_.emplace_back(x, y);
    coverage_->forget_seen(x, y, blob_forget_radius_, -1);
    RCLCPP_INFO(get_logger(), "LiDAR blob at (%.2f, %.2f), no object recorded there: a standing object? look at it",
      x, y);
  }
}

void PlanningMaster::mark_edge_viewed()
{
  if (!edge_need_view_ || !coverage_) {
    return;
  }
  for (auto & c : edge_pending_) {
    double cx = 0.0;
    double cy = 0.0;
    if (!c.viewed && coverage_->visible_now(c.x, c.y, edge_view_margin_, edge_view_range_, cx, cy)) {
      c.viewed = true;
      RCLCPP_INFO(get_logger(), "edge candidate at (%.2f, %.2f): in a valid view (camera at %.2f, %.2f)", c.x, c.y,
        cx, cy);
    }
  }
}

void PlanningMaster::check_edge_candidates()
{
  const auto objects = targets_->floor_objects();
  const auto object_near = [&objects](double x, double y, double r) {
      for (const auto & o : objects) {
        if (std::hypot(o.x - x, o.y - y) <= r) {
          return true;
        }
      }
      return false;
    };
  // new candidates: forget their floor once
  for (const auto & [x, y] : search_->take_edge_candidates()) {
    bool known = search_->rejected(x, y) || object_near(x, y, 0.15);
    for (const auto & c : edge_pending_) {
      known = known || std::hypot(c.x - x, c.y - y) < 0.20;
    }
    if (known || !coverage_ || !coverage_->has_map()) {
      continue;
    }
    edge_pending_.push_back({x, y, search_->scans_done()});
    coverage_->forget_seen(x, y, edge_forget_radius_, -1);
    RCLCPP_INFO(get_logger(), "edge candidate at (%.2f, %.2f) (cut by the image border, far): go there and look", x, y);
  }
  // undecided and not looked at yet: its circle stays unseen (views keep marking it), a frontier leads there
  if (edge_need_view_) {
    for (const auto & c : edge_pending_) {
      if (!c.viewed) {
        coverage_->unmark_seen(c.x, c.y, edge_forget_radius_);
      }
    }
  }
  // a finished scan near a candidate decides it
  if (search_->scans_done() == edge_scans_seen_) {
    return;
  }
  edge_scans_seen_ = search_->scans_done();
  const auto r = search_->last_scan_pose();
  if (!r) {
    return;
  }
  for (auto it = edge_pending_.begin(); it != edge_pending_.end();) {
    const bool undecided = edge_need_view_ ? !it->viewed :
      std::hypot(it->x - r->x, it->y - r->y) > edge_check_range_;
    if (it->after_scan >= edge_scans_seen_ || undecided) {
      ++it;
      continue;
    }
    if (object_near(it->x, it->y, 0.25)) {
      RCLCPP_INFO(get_logger(), "edge candidate at (%.2f, %.2f): object recorded there", it->x, it->y);
    } else {
      search_->add_empty_area(it->x, it->y, edge_empty_radius_);
      RCLCPP_INFO(get_logger(), "edge candidate at (%.2f, %.2f): nothing there, area (%.2f m) not looked at again",
        it->x, it->y, edge_empty_radius_);
    }
    it = edge_pending_.erase(it);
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
