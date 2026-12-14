#include "logicat_mission/tasks/pick.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "logicat_mission/tasks/floor_geometry.hpp"

namespace logicat_mission
{

namespace
{
// perception.plane_*: read by Search and Pick on the same node, declared once.
double shared_param(rclcpp::Node & node, const std::string & name, double def)
{
  return node.has_parameter(name) ? node.get_parameter(name).as_double() : node.declare_parameter(name, def);
}
}  // namespace

Pick::Pick(rclcpp::Node & node, EventSink sink, RobotState & robot, ArmMotion & arm, TargetPlanner & targets,
  PlanningIO & io)
: node_(node), sink_(std::move(sink)), robot_(robot), arm_(arm), targets_(targets), io_(io),
  wait_started_(0, 0, node.get_clock()->get_clock_type())
{
  reach_x_min_ = node_.declare_parameter("pick.reach_x_min", reach_x_min_);
  reach_x_max_ = node_.declare_parameter("pick.reach_x_max", reach_x_max_);
  reach_y_ = node_.declare_parameter("pick.reach_y", reach_y_);
  standing_reach_x_max_ = node_.declare_parameter("pick.standing_reach_x_max", standing_reach_x_max_);
  standing_reach_y_ = node_.declare_parameter("pick.standing_reach_y", standing_reach_y_);
  match_radius_ = node_.declare_parameter("pick.match_radius", match_radius_);
  class_from_check_ = node_.declare_parameter("pick.class_from_check", class_from_check_);
  // After the approach the pick is always tried (user 2026-12-13): a check that does not find the object, cannot tell
  // its class or has no view does not end the attempt; the VLA pick server looks for itself. Out of reach still goes
  // to the in-place correction.
  always_try_ = node_.declare_parameter("pick.always_try", always_try_);
  for (double d : node_.declare_parameter("pick.look_again_joint1_deg", std::vector<double>{})) {
    look_offsets_.push_back(d * M_PI / 180.0);
  }
  still_time_ = node_.declare_parameter("pick.still_time", still_time_);
  still_timeout_ = node_.declare_parameter("pick.still_timeout", still_timeout_);
  settle_ = node_.get_parameter("search.settle").as_double();
  frames_ = static_cast<int>(node_.get_parameter("search.frames").as_int());
  observe_joint1_ = node_.declare_parameter("pick.observe_joint1_deg", 0.0) * M_PI / 180.0;
  plane_limits_.max_tilt =
    shared_param(node_, "perception.plane_max_tilt_deg", plane_limits_.max_tilt * 180.0 / M_PI) * M_PI / 180.0;
  plane_limits_.max_height_error =
    shared_param(node_, "perception.plane_max_height_error", plane_limits_.max_height_error);
  grasp_height_ratio_ = node_.declare_parameter("pick.grasp_height_ratio", grasp_height_ratio_);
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
  skip_check_ = false;
  last_blind_ = false;
  look_idx_ = 0;
  wait_started_ = node_.now();
  wait_still();
}

void Pick::recheck_after_blind(uint64_t request_id, int32_t object_id)
{
  axis_cleared_.insert(object_id);
  start(request_id, object_id);
  look_idx_ = look_offsets_.size();   // the looks were used before the blind try: one look from here, then decide
}

void Pick::start_without_check(uint64_t request_id, int32_t object_id)
{
  start(request_id, object_id);
  skip_check_ = running_;
}

void Pick::cancel()
{
  if (running_) {
    arm_.cancel();
  }
  running_ = false;
  io_.cancel_detect(detect_token_);
  io_.cancel_after(timer_token_);
}

// 1. Base still (docs 4.5): /odom below pick.still_* for pick.still_time (checked every 0.1 s in the master tick).
void Pick::wait_still()
{
  const uint64_t id = request_id_;
  timer_token_ = io_.after(0.1, [this, id]() {
      if (id != request_id_ || !running_) {
        return;
      }
      if (robot_.still(still_time_)) {
        skip_check_ ? execute_recorded() : observe();
      } else if (still_timeout_ > 0.0 && (io_.now() - wait_started_).seconds() > still_timeout_) {
        error("base did not stand still");
      } else {
        wait_still();
      }
    });
}

// 2. Look at the object again from the stopping pose.
void Pick::observe()
{
  observe_at(observe_joint1_);
}

bool Pick::look_again()
{
  if (look_idx_ >= look_offsets_.size()) {
    return false;
  }
  const auto o = targets_.object(object_id_);
  const auto robot = robot_.pose();
  if (!o || !robot) {
    return false;
  }
  const double dx = o->pose.pose.position.x - robot->x;
  const double dy = o->pose.pose.position.y - robot->y;
  const double bx = std::cos(robot->yaw) * dx + std::sin(robot->yaw) * dy;
  const double by = -std::sin(robot->yaw) * dx + std::cos(robot->yaw) * dy;
  const double aim = std::atan2(by, bx + 0.08);   // from the joint1 axis, 0.08 m behind base_link
  const double j1 = std::clamp(aim + look_offsets_[look_idx_], -1.5, 1.5);
  ++look_idx_;
  RCLCPP_INFO(node_.get_logger(), "pick check: look again at joint1 %.0f deg (%zu/%zu)", j1 * 180.0 / M_PI, look_idx_,
    look_offsets_.size());
  observe_at(j1);
  return true;
}

void Pick::observe_at(double joint1)
{
  const uint64_t id = request_id_;
  arm_.observe(joint1, [this, id](bool ok, const std::string & why) {
      if (id != request_id_ || !running_) {
        return;
      }
      if (!ok) {
        error("arm to observation pose: " + why);
        return;
      }
      timer_token_ = io_.after(settle_, [this, id]() {
          if (id != request_id_ || !running_) {
            return;
          }
          Detect::Goal g;
          g.detect_bins = false;
          g.frames = static_cast<uint8_t>(frames_);
          detect_token_ = io_.detect(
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
    if (try_recorded()) {
      return;
    }
    report_check(CheckReason::NoView, !r.floor_valid ? "no floor plane" : "no pose");
    return;
  }
  const double ox = o->pose.pose.position.x;
  const double oy = o->pose.pose.position.y;
  const logicat_interfaces::msg::Detection * best = nullptr;
  FloorPoint best_p;
  double best_d = match_radius_;
  const auto pc = check_floor_plane(r.floor_plane, *tf, plane_limits_.max_tilt, plane_limits_.max_height_error);
  const bool plane_ok = plane_limits_.max_tilt <= 0.0 || pc.ok;
  if (!plane_ok) {
    RCLCPP_WARN(node_.get_logger(), "pick check: floor plane %.0f deg / %.2f m off TF, positions by TF",
      pc.tilt * 180.0 / M_PI, pc.height_error);
  }
  if (in_bin_zone_ && in_bin_zone_(ox, oy)) {   // the record followed detections into a bin (16:16 object 3)
    report_check(CheckReason::NotFound, "recorded inside the bin zone");
    return;
  }
  int in_bins = 0;
  for (const auto & d : r.detections) {
    if (d.object_class.rfind("bin_", 0) == 0) {
      continue;
    }
    const auto p = plane_ok ? floor_to_map(d.position, d.yaw, r.floor_plane, *tf) :
      std::optional<FloorPoint>(tf_to_map(d.position, d.yaw, *tf));
    if (p && in_bin_zone_ && in_bin_zone_(p->x, p->y)) {   // in a bin or its front: never the object
      ++in_bins;
      continue;
    }
    if (p && std::hypot(p->x - ox, p->y - oy) <= best_d) {
      best = &d;
      best_p = *p;
      best_d = std::hypot(p->x - ox, p->y - oy);
    }
  }
  if (in_bins > 0) {
    RCLCPP_INFO(node_.get_logger(), "pick check: %d detection(s) in the bin zone ignored", in_bins);
  }
  if (!best) {
    if (look_again()) {
      return;
    }
    // nothing at all at the place (depth and VLM): gone, no blind try (user 2026-12-13 17:1x: 34 s to C3 with the
    // blind VLA in between). The blind try stays for something seen but unclear (class, no view).
    report_check(CheckReason::NotFound, "not within " + std::to_string(match_radius_) + " m of the expected place");
    return;
  }
  // Cut by the jaw mask or the image border: turn the arm and look at it whole before anything else (user
  // 2026-12-13: a bottle half behind the jaw was renamed carton). After the last look a partial view still gives the
  // position, never the class.
  if (best->partial && look_again()) {
    return;
  }
  targets_.update_position(object_id_, best_p.x, best_p.y);  // C1 re-approaches from the fresh position
  if (axis_cleared_.count(object_id_) && !best->partial) {
    // the blind try failed on the recorded long axis: the one seen now replaces it (C4 plans along it)
    axis_cleared_.erase(object_id_);
    RCLCPP_INFO(node_.get_logger(), "pick check: object %d long axis replaced: %.0f deg (seen again after the blind try)",
      object_id_, best_p.yaw * 180.0 / M_PI);
    targets_.update_yaw(object_id_, best_p.yaw, best->posture);
  }
  const bool decided = best->object_class == FloorObject::CLASS_CAN ||
    best->object_class == FloorObject::CLASS_BOTTLE || best->object_class == FloorObject::CLASS_CARTON;
  if (best->partial && !look_offsets_.empty()) {   // look_again off (default): as before
    RCLCPP_INFO(node_.get_logger(), "pick check: object %d still partly seen (as %s): class kept as %s", object_id_,
      best->object_class.c_str(), o->object_class.c_str());
  } else if (decided && best->object_class != o->object_class && best->size_off) {
    // the VLM's class with a size outside its range (part hidden, e.g. a bottle's neck behind the jaw read "can 0.97"
    // at 79 mm, user 2026-12-13 17:0x): keep the class seen consistently while searching and approaching
    RCLCPP_INFO(node_.get_logger(), "pick check: object %d seen up close as %s but its size is off: keeps %s",
      object_id_, best->object_class.c_str(), o->object_class.c_str());
  } else if (class_from_check_ && decided && best->object_class != o->object_class) {
    // up close the VLM says otherwise: its class wins (user 2026-12-13), not a failed check
    RCLCPP_INFO(node_.get_logger(), "pick check: object %d seen up close as %s (recorded %s): class updated",
      object_id_, best->object_class.c_str(), o->object_class.c_str());
    targets_.update_class(object_id_, best->object_class, best->posture);
  } else if (best->object_class != o->object_class || best->object_class == FloorObject::CLASS_UNKNOWN) {
    if (look_again()) {
      return;
    }
    if (always_try_ && !blind_tried_.count(object_id_)) {   // the recorded class, the position just seen; once
      blind_tried_.insert(object_id_);
      last_blind_ = true;
      RCLCPP_INFO(node_.get_logger(), "pick check: seen as %s, recorded %s: pick anyway once (always_try)",
        best->object_class.c_str(), o->object_class.c_str());
      last_yaw_ = best_p.yaw;
      execute_recorded();
      return;
    }
    if (always_try_ && best->object_class == FloorObject::CLASS_UNKNOWN) {
      // depth found something, the VLM says it is no object, and the blind try is used up: gone (C3, user 2026-12-13)
      report_check(CheckReason::NotFound, "the VLM sees no object there (blind try used)");
      return;
    }
    report_check(CheckReason::ClassUnknown, "seen as " + best->object_class);
    return;
  }
  // Object in base_link
  const double dx = best_p.x - robot->x;
  const double dy = best_p.y - robot->y;
  const double bx = std::cos(robot->yaw) * dx + std::sin(robot->yaw) * dy;
  const double by = -std::sin(robot->yaw) * dx + std::cos(robot->yaw) * dy;
  // A partly seen object goes on to the pick: execute_pick looks again as the VLA tests did (camera down / to the
  // side, learning/smolvla/pick_detect.py) and fails F20 when it still cannot see it whole.
  last_bx_ = bx;
  last_by_ = by;
  last_yaw_ = best_p.yaw;
  const bool standing = o->posture != FloorObject::POSTURE_LYING;
  const double x_max = standing && standing_reach_x_max_ > 0.0 ? standing_reach_x_max_ : reach_x_max_;
  const double y_max = standing && standing_reach_y_ > 0.0 ? standing_reach_y_ : reach_y_;
  if (bx < reach_x_min_ || bx > x_max || std::fabs(by) > y_max) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), "at x %.3f, y %.3f m%s", bx, by, best->partial ? ", partly seen" : "");
    report_check(CheckReason::NotInReach, buf);
    return;
  }
  if (robot_.gripper_holds()) {
    error("gripper is not empty");
    return;
  }
  const auto now_o = targets_.object(object_id_);   // class may have been updated above
  execute(now_o ? *now_o : *o, bx, by, best_p.yaw - robot->yaw);
}

bool Pick::try_recorded()
{
  const auto o = targets_.object(object_id_);
  if (!always_try_ || !o) {
    return false;
  }
  if (blind_tried_.count(object_id_)) {   // one blind try per object (user 2026-12-13 16:1x)
    RCLCPP_INFO(node_.get_logger(), "pick check: object %d already had its blind try: not tried again", object_id_);
    return false;
  }
  blind_tried_.insert(object_id_);
  last_blind_ = true;
  const auto & q = o->pose.pose.orientation;
  last_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  RCLCPP_INFO(node_.get_logger(), "pick check: object %d not confirmed: pick anyway at its recorded place (always_try)",
    object_id_);
  execute_recorded();
  return true;
}

// 3b. After the in-place correction: no new look, the object where the last check put it (map), seen from here.
void Pick::execute_recorded()
{
  const auto o = targets_.object(object_id_);
  const auto robot = robot_.pose();
  if (!o || !robot) {
    error(!o ? "no record of the object" : "no robot pose");
    return;
  }
  const double dx = o->pose.pose.position.x - robot->x;
  const double dy = o->pose.pose.position.y - robot->y;
  const double bx = std::cos(robot->yaw) * dx + std::sin(robot->yaw) * dy;
  const double by = -std::sin(robot->yaw) * dx + std::cos(robot->yaw) * dy;
  last_bx_ = bx;
  last_by_ = by;
  if (robot_.gripper_holds()) {
    error("gripper is not empty");
    return;
  }
  RCLCPP_INFO(node_.get_logger(), "pick: corrected in place, no new check (object at x %.3f, y %.3f m)", bx, by);
  execute(*o, bx, by, last_yaw_ - robot->yaw);
}

// 4. ArmGoal PICK to control, then our gripper confirmation and the carry pose.
void Pick::execute(const FloorObject & o, double bx, double by, double byaw)
{
  ArmMotion::ArmGoal g;
  g.target.header.frame_id = robot_.base_frame();
  g.target.header.stamp = io_.now();
  g.target.point.x = bx;
  g.target.point.y = by;
  g.object_class = o.object_class;
  g.posture = o.posture;
  g.yaw = static_cast<float>(byaw);
  g.grasp_height_ratio = static_cast<float>(grasp_height_ratio_);
  g.object_height = static_cast<float>(o.height);
  g.joint1 = std::nanf("");
  RCLCPP_INFO(node_.get_logger(), "pick %s at x %.3f, y %.3f m", o.object_class.c_str(), bx, by);
  const uint64_t id = request_id_;
  arm_.pick(g, [this, id](const ArmMotion::ArmStatus & s) {
      if (id != request_id_ || !running_) {
        return;
      }
      if (s.state == ArmMotion::ArmStatus::CANCELED) {
        error("pick canceled by control");
        return;
      }
      if (s.state != ArmMotion::ArmStatus::SUCCEEDED) {
        report_execute(false, s.fault.code.empty() ?
        make_fault(FaultCode::F90_MODULE_ERROR, "pick failed without a fault code") : s.fault);
        return;
      }
      if (!s.fault.code.empty()) {  // D5: success wins
        RCLCPP_WARN(node_.get_logger(), "pick succeeded with fault %s, ignored", s.fault.code.c_str());
      }
      if (robot_.trust_pick()) {
        robot_.set_held(true);   // the executor said it holds: held until put down (grip.trust_pick)
      }
      if (!robot_.gripper_holds()) {  // our own check (docs 4.5)
        report_execute(false, make_fault(FaultCode::F21_GRASP_MISSED, "gripper closed on nothing"));
        return;
      }
      arm_.to_pose("carry", [this, id](bool ok, const std::string & why) {
          if (id != request_id_ || !running_) {
            return;
          }
          ok ? report_execute(true, FaultCode()) : error("arm to carry pose: " + why);
        });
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
