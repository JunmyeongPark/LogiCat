#include "logicat_mission/tasks/pick.hpp"

#include <cmath>
#include <limits>

#include "logicat_mission/tasks/floor_geometry.hpp"

namespace logicat_mission
{

Pick::Pick(rclcpp::Node & node, EventSink sink, RobotState & robot, ArmMotion & arm, TargetPlanner & targets)
: node_(node), sink_(std::move(sink)), robot_(robot), arm_(arm), targets_(targets),
  detect_(node, node.get_parameter("perception.detect_action").as_string()),
  exec_(node, node.declare_parameter("pick.action", std::string("/execute_pick"))),
  wait_started_(0, 0, node.get_clock()->get_clock_type())
{
  reach_x_min_ = node_.declare_parameter("pick.reach_x_min", reach_x_min_);
  reach_x_max_ = node_.declare_parameter("pick.reach_x_max", reach_x_max_);
  reach_y_ = node_.declare_parameter("pick.reach_y", reach_y_);
  match_radius_ = node_.declare_parameter("pick.match_radius", match_radius_);
  still_time_ = node_.declare_parameter("pick.still_time", still_time_);
  still_timeout_ = node_.declare_parameter("pick.still_timeout", still_timeout_);
  settle_ = node_.get_parameter("search.settle").as_double();
  frames_ = static_cast<int>(node_.get_parameter("search.frames").as_int());
  observe_joint1_ = node_.declare_parameter("pick.observe_joint1_deg", 0.0) * M_PI / 180.0;
  grasp_height_ratio_ = node_.declare_parameter("pick.grasp_height_ratio", grasp_height_ratio_);
  exec_timeout_ = node_.declare_parameter("pick.executor_timeout", exec_timeout_);
  // Gripper Goal Current per class, raw DYNAMIXEL units (VLA plan A1); 0 = executor default.
  for (const auto & [cls, def] : std::map<std::string, int64_t>{{"can", 90}, {"bottle", 90}, {"carton", 60}}) {
    goal_current_[cls] = node_.declare_parameter("pick.goal_current." + cls, def);
  }
}

void Pick::start(uint64_t request_id, int32_t object_id)
{
  cancel();
  request_id_ = request_id;
  running_ = true;
  object_id_ = object_id;
  if (!targets_.object(object_id)) {
    error("unknown object " + std::to_string(object_id));
    return;
  }
  wait_started_ = node_.now();
  wait_still();
}

void Pick::cancel()
{
  if (running_) {
    arm_.cancel();
  }
  running_ = false;
  detect_.cancel();
  exec_.cancel();
  if (timer_) {
    timer_->cancel();
  }
}

// 1. Base still (docs 4.5): /odom below pick.still_* for pick.still_time.
void Pick::wait_still()
{
  const uint64_t id = request_id_;
  timer_ = node_.create_wall_timer(std::chrono::milliseconds(100), [this, id]() {
      if (id != request_id_ || !running_) {
        timer_->cancel();
        return;
      }
      if (robot_.still(still_time_)) {
        timer_->cancel();
        observe();
      } else if ((node_.now() - wait_started_).seconds() > still_timeout_) {
        timer_->cancel();
        error("base did not stand still");
      }
    });
}

// 2. Look at the object again from the stopping pose.
void Pick::observe()
{
  const uint64_t id = request_id_;
  arm_.observe(observe_joint1_, [this, id](bool ok, const std::string & why) {
      if (id != request_id_ || !running_) {
        return;
      }
      if (!ok) {
        error("arm to observation pose: " + why);
        return;
      }
      timer_ = node_.create_wall_timer(std::chrono::duration<double>(settle_), [this, id]() {
          timer_->cancel();
          if (id != request_id_ || !running_) {
            return;
          }
          Detect::Goal g;
          g.detect_bins = false;
          g.frames = static_cast<uint8_t>(frames_);
          detect_.send(
            g,
            [this, id](const ActionCall<Detect>::Result & r) {
              if (id != request_id_ || !running_) {
                return;
              }
              r.result ? check(*r.result) : error("detect returned no result");
            },
            [this, id](const std::string & why) {
              if (id == request_id_) {
                error(why);
              }
            });
        });
    });
}

// 3. Grasp check (docs 4.5): found again, class decided, in reach.
void Pick::check(const Detect::Result & r)
{
  if (is_hardware_code(r.fault.code)) {
    report_execute(false, r.fault);
    return;
  }
  const auto o = targets_.object(object_id_);
  const auto tf = robot_.lookup(robot_.map_frame(), r.header.frame_id, rclcpp::Time(r.header.stamp));
  const auto robot = robot_.pose();
  if (!o) {
    report_check(CheckReason::NotFound, "no record of the object");
    return;
  }
  if (!tf || !robot || !r.floor_valid) {  // the camera could not check it: not a sign that it moved (C13)
    report_check(CheckReason::NoView, !r.floor_valid ? "no floor plane" : "no pose");
    return;
  }
  const double ox = o->pose.pose.position.x;
  const double oy = o->pose.pose.position.y;
  const logicat_interfaces::msg::Detection * best = nullptr;
  FloorPoint best_p;
  double best_d = match_radius_;
  for (const auto & d : r.detections) {
    if (d.object_class.rfind("bin_", 0) == 0) {
      continue;
    }
    const auto p = floor_to_map(d.position, d.yaw, r.floor_plane, *tf);
    if (p && std::hypot(p->x - ox, p->y - oy) <= best_d) {
      best = &d;
      best_p = *p;
      best_d = std::hypot(p->x - ox, p->y - oy);
    }
  }
  if (!best) {
    report_check(CheckReason::NotFound, "not within " + std::to_string(match_radius_) + " m of the expected place");
    return;
  }
  targets_.update_position(object_id_, best_p.x, best_p.y);  // C1 re-approaches from the fresh position
  if (best->object_class != o->object_class || best->object_class == FloorObject::CLASS_UNKNOWN) {
    report_check(CheckReason::ClassUnknown, "seen as " + best->object_class);
    return;
  }
  // Object in base_link
  const double dx = best_p.x - robot->x;
  const double dy = best_p.y - robot->y;
  const double bx = std::cos(robot->yaw) * dx + std::sin(robot->yaw) * dy;
  const double by = -std::sin(robot->yaw) * dx + std::cos(robot->yaw) * dy;
  if (best->partial || bx < reach_x_min_ || bx > reach_x_max_ || std::fabs(by) > reach_y_) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "at x %.3f, y %.3f m%s", bx, by, best->partial ? ", partly seen" : "");
    report_check(CheckReason::NotInReach, buf);
    return;
  }
  if (robot_.gripper_holds()) {
    error("gripper is not empty");
    return;
  }
  execute(*o, bx, by, best_p.yaw - robot->yaw);
}

// 4. Executor, then gripper confirmation and carry pose.
void Pick::execute(const FloorObject & o, double bx, double by, double byaw)
{
  ExecutePick::Goal g;
  g.object_class = o.object_class;
  g.posture = o.posture;
  g.object_pose.header.frame_id = robot_.base_frame();
  g.object_pose.header.stamp = node_.now();
  g.object_pose.pose.position.x = bx;
  g.object_pose.pose.position.y = by;
  g.object_pose.pose.orientation = quaternion_from_yaw(byaw);
  g.grasp_height = static_cast<float>(o.height * grasp_height_ratio_);
  const auto it = goal_current_.find(o.object_class);
  g.gripper_goal_current = static_cast<int16_t>(it == goal_current_.end() ? 0 : it->second);
  g.task_text = "pick up the " + o.object_class;
  g.timeout = static_cast<float>(exec_timeout_);
  RCLCPP_INFO(node_.get_logger(), "pick %s at x %.3f, y %.3f m", o.object_class.c_str(), bx, by);
  const uint64_t id = request_id_;
  exec_.send(
    g,
    [this, id](const ActionCall<ExecutePick>::Result & r) {
      if (id != request_id_ || !running_) {
        return;
      }
      if (!r.result) {
        error("execute_pick returned no result");
        return;
      }
      if (!r.result->success) {
        report_execute(false, r.result->fault);
        return;
      }
      if (!r.result->fault.code.empty()) {  // D5: success wins
        RCLCPP_WARN(node_.get_logger(), "pick succeeded with fault %s, ignored", r.result->fault.code.c_str());
      }
      if (!robot_.gripper_holds()) {  // our own check (docs 4.5)
        report_execute(false, make_fault(FaultCode::F21_GRASP_MISSED, "gripper closed on nothing"));
        return;
      }
      arm_.move(arm_.carry_pose(), [this, id](bool ok, const std::string & why) {
          if (id != request_id_ || !running_) {
            return;
          }
          ok ? report_execute(true, FaultCode()) : error("arm to carry pose: " + why);
        });
    },
    [this, id](const std::string & why) {
      if (id == request_id_) {
        error(why);
      }
    });
}

void Pick::report_check(CheckReason reason, const std::string & detail)
{
  if (!running_) {
    return;
  }
  running_ = false;
  RCLCPP_INFO(node_.get_logger(), "pick check failed: %s", detail.c_str());
  Event e;
  e.type = EventType::PickResult;
  e.module = Module::Pick;
  e.request_id = request_id_;
  e.object_id = object_id_;
  e.stage = CheckStage::Check;
  e.reason = reason;
  e.detail = detail;
  sink_(e);
}

void Pick::report_execute(bool success, const FaultCode & fault)
{
  if (!running_) {
    return;
  }
  running_ = false;
  Event e;
  e.type = EventType::PickResult;
  e.module = Module::Pick;
  e.request_id = request_id_;
  e.object_id = object_id_;
  e.stage = CheckStage::Execute;
  e.success = success;
  e.fault = fault;
  sink_(e);
}

void Pick::error(const std::string & detail)
{
  if (!running_) {
    return;
  }
  running_ = false;
  Event e;
  e.type = EventType::Error;
  e.module = Module::Pick;
  e.request_id = request_id_;
  e.object_id = object_id_;
  e.detail = detail;
  sink_(e);
}

}  // namespace logicat_mission
