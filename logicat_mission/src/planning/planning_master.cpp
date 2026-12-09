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

  // Order matters: later modules read parameters declared by earlier ones (grip.*, search.*, perception.*).
  robot_ = std::make_unique<RobotState>(*this);
  targets_ = std::make_unique<TargetPlanner>(*this, *robot_);
  sm_ = std::make_unique<MissionStateMachine>(*targets_, limits);
  sm_->context().objects_goal = static_cast<uint8_t>(declare_parameter("objects_goal", 3));
  arm_ = std::make_unique<ArmMotion>(*this, *robot_);
  auto sink = [this](const Event & e) {post(e);};
  planner_ = std::make_unique<PathPlanner>(*this, sink, robot_->map_frame());
  tracker_ = std::make_unique<PathTracker>(*this, sink, *robot_);
  search_ = std::make_unique<Search>(*this, sink, *robot_, *arm_, *targets_);
  coverage_ = std::make_unique<CoverageMap>(*this, *robot_);
  targets_->set_frontier_source(coverage_.get());
  targets_->set_approach_check([this](const Pose2D & p) {return coverage_->footprint_clear(p);},
    planner_->config().approach_lead);
  // Views while driving: the arm is in the drive pose (empty-handed; the observation pose since 2026-12-04) or in the
  // carry pose (holding). Mark the polygon of the pose the arm is in now, nothing while it moves between poses.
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
  if (drive_rate > 0.0) {
    drive_detect_call_ = std::make_unique<ActionCall<logicat_interfaces::action::Detect>>(
      *this, get_parameter("perception.detect_action").as_string());
    drive_detect_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / drive_rate), [this]() {drive_detect();});
  }
  pick_ = std::make_unique<Pick>(*this, sink, *robot_, *arm_, *targets_);
  place_ = std::make_unique<Place>(*this, sink, *robot_, *arm_, *targets_);

  // Room to turn (turn_clearance.hpp): the footprint of the coverage map (nav2.yaml), the object ring of the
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
  RCLCPP_INFO(get_logger(), "room to turn: %s, objects closer than %.3f m are moved out first",
    turn_clearance_on_ ? "on" : "off", tp.radius);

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
}

void PlanningMaster::drive_detect()
{
  const auto & c = sm_->context();
  if (drive_detect_busy_ || sm_->state() != MissionState::PATH_TRACKING || c.task.kind == TaskKind::Retreat ||
    tracker_->mode() != MissionState::MODE_NORMAL)
  {
    return;
  }
  logicat_interfaces::action::Detect::Goal g;
  g.detect_bins = !targets_->bins_confirmed();
  g.frames = 1;
  drive_detect_busy_ = true;
  drive_detect_call_->send(
    g,
    [this](const ActionCall<logicat_interfaces::action::Detect>::Result & r) {
      drive_detect_busy_ = false;
      if (r.result && !is_hardware_code(r.result->fault.code)) {
        search_->register_result(*r.result, ViewKind::Drive, !targets_->bins_confirmed());
      }
    },
    [this](const std::string &) {drive_detect_busy_ = false;});
}

void PlanningMaster::post(const Event & e)
{
  std::lock_guard<std::mutex> lock(queue_mutex_);
  queue_.push_back(e);
}

void PlanningMaster::tick()
{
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
    if (auto t = sm_->handle(e)) {
      apply(*t);
    } else if (e.module != Module::None && e.request_id == sm_->context().request_id) {
      RCLCPP_WARN(get_logger(), "%s: %s event ignored in %s (%s)", module_name(e.module),
        e.type == EventType::Error ? "error" : e.type == EventType::Timeout ? "timeout" : "result",
        mission_state_name(sm_->state()), e.detail.c_str());
    }
  }
  publish_state(false);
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
          const auto free = [this](const Pose2D & q) {return coverage_->footprint_clear(q);};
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
            const auto kind = sm_->context().task.kind;
            planner_->start(id, g, kind == TaskKind::Object || kind == TaskKind::Bin);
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
        make_room_to_turn(id, unstick_then_plan);
        break;
      }

    case MissionState::PATH_TRACKING:
      if (c.task.kind == TaskKind::Retreat) {
        tracker_->start_retreat(id);
        arm_deadline(Module::Track, timeouts_.retreat);
      } else {
        const bool approach = c.task.kind == TaskKind::Object || c.task.kind == TaskKind::Bin;
        if (c.task.kind == TaskKind::Object) {
          targets_->set_active_object(c.task.target_id);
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
        tracker_->start(id, planner_->path(), len, approach);
        arm_deadline(Module::Track,
          std::max(timeouts_.track_min, timeouts_.track_factor * len / timeouts_.track_speed));
      }
      break;

    case MissionState::PICK:
      targets_->set_active_object(c.task.target_id);
      pick_->start(id, c.task.target_id);
      arm_deadline(Module::Pick, timeouts_.pick);
      break;

    case MissionState::PLACE:
      if (c.dropping) {  // X1, X4: (back up,) turn around, put the held object down behind
        put_down_behind(id);
      } else {
        place_->start(id, targets_->held_object(), c.task.target_id);
        arm_deadline(Module::Place, timeouts_.place);
      }
      break;

    case MissionState::FAULT:
      cancel_all();  // stop the base and every request, also when the row did not ask for it
      start_recovery(id);
      arm_deadline(Module::Recovery, timeouts_.recovery);
      break;

    case MissionState::DONE:
      arm_->move(arm_->drive_pose(), [this](bool ok, const std::string & why) {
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

// ---- room to turn (turn_clearance.hpp, docs/mission-flow.md) ---------------------------------------------------

void PlanningMaster::make_room_to_turn(uint64_t id, std::function<void()> next)
{
  const auto r = robot_->pose();
  if (!turn_clearance_on_ || !r) {
    next();
    return;
  }
  const auto & c = sm_->context();
  const auto free = [this](const Pose2D & p) {return coverage_->footprint_clear(p);};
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
  const auto free = [this](const Pose2D & p) {return coverage_->footprint_clear(p);};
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
  const auto free = [this](const Pose2D & p) {return coverage_->footprint_clear(p);};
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
    const auto free = [this](const Pose2D & p) {return coverage_->footprint_clear(p);};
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
  arm_->move(holding ? arm_->carry_pose() : arm_->drive_pose(),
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

}  // namespace logicat_mission
