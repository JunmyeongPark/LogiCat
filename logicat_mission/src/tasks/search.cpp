#include "logicat_mission/tasks/search.hpp"

#include <algorithm>
#include <cmath>

#include "logicat_mission/tasks/floor_geometry.hpp"

namespace logicat_mission
{

namespace
{
std::vector<double> degrees_param(rclcpp::Node & node, const std::string & name, const std::vector<double> & def)
{
  std::vector<double> rad;
  for (double d : node.declare_parameter(name, def)) {
    rad.push_back(d * M_PI / 180.0);
  }
  return rad;
}
}  // namespace

Search::Search(rclcpp::Node & node, EventSink sink, RobotState & robot, ArmMotion & arm, TargetPlanner & targets)
: node_(node), sink_(std::move(sink)), robot_(robot), arm_(arm), targets_(targets),
  detect_(node, node.declare_parameter("perception.detect_action", std::string("/detect")))
{
  angles_ = degrees_param(node_, "search.joint1_angles_deg", {-60.0, -30.0, 0.0, 30.0, 60.0});
  narrow_angles_ = degrees_param(node_, "search.narrow_angles_deg", {-15.0, 0.0, 15.0});
  bin_angles_ = degrees_param(node_, "search.bin_look_angles_deg", {-30.0, 0.0, 30.0});
  settle_ = node_.declare_parameter("search.settle", settle_);
  frames_ = static_cast<int>(node_.declare_parameter("search.frames", static_cast<int64_t>(frames_)));
}

void Search::start(uint64_t request_id, bool detect_bins, ScanMode mode)
{
  cancel();
  request_id_ = request_id;
  running_ = true;
  detect_bins_ = detect_bins;
  plan_.clear();
  if (mode == ScanMode::TagOnly) {
    plan_.push_back(Step{0.0, true});
  } else {
    for (double a : mode == ScanMode::Narrow ? narrow_angles_ : angles_) {
      plan_.push_back(Step{a, false});
    }
    if (detect_bins && mode == ScanMode::Full) {
      for (double a : bin_angles_) {
        plan_.push_back(Step{a, true});
      }
    }
  }
  step_ = 0;
  valid_steps_ = 0;
  objects_seen_ = 0;
  bins_seen_ = 0;
  found_.clear();
  RCLCPP_INFO(node_.get_logger(), "search: %zu steps%s", plan_.size(), detect_bins ? ", bins too" : "");
  next_step();
}

void Search::cancel()
{
  if (running_) {
    arm_.cancel();
  }
  running_ = false;
  detect_.cancel();
  if (settle_timer_) {
    settle_timer_->cancel();
  }
}

void Search::next_step()
{
  const uint64_t id = request_id_;
  if (step_ >= plan_.size()) {
    // Back to the drive pose before reporting; the next state drives.
    arm_.move(arm_.drive_pose(), [this, id](bool ok, const std::string & why) {
        if (id != request_id_ || !running_) {
          return;
        }
        ok ? finish() : error("arm to drive pose: " + why);
      });
    return;
  }
  const auto step = plan_[step_];
  auto moved = [this, id](bool ok, const std::string & why) {
      if (id != request_id_ || !running_) {
        return;
      }
      if (!ok) {
        error("arm to observation pose: " + why);
        return;
      }
      if (settle_timer_) {
        settle_timer_->cancel();
      }
      settle_timer_ = node_.create_wall_timer(
        std::chrono::duration<double>(settle_), [this, id]() {
          settle_timer_->cancel();
          if (id == request_id_ && running_) {
            detect();
          }
        });
    };
  if (step.bin_look) {
    arm_.look_for_bins(step.joint1, moved);
  } else {
    arm_.observe(step.joint1, moved);
  }
}

void Search::detect()
{
  Detect::Goal g;
  g.detect_bins = detect_bins_;
  g.frames = static_cast<uint8_t>(frames_);
  const uint64_t id = request_id_;
  detect_.send(
    g,
    [this, id](const ActionCall<Detect>::Result & r) {
      if (id != request_id_ || !running_) {
        return;
      }
      if (!r.result) {
        error("detect returned no result");
        return;
      }
      on_detect(*r.result);
    },
    [this, id](const std::string & why) {
      if (id == request_id_) {
        error(why);
      }
    });
}

void Search::on_detect(const Detect::Result & r)
{
  if (is_hardware_code(r.fault.code)) {  // H03: camera stopped
    report(r.fault, -1);
    return;
  }
  if (register_result(r, plan_[step_].bin_look ? ViewKind::None : ViewKind::Observe, detect_bins_)) {
    ++valid_steps_;
  } else {
    RCLCPP_WARN(node_.get_logger(), "search step %zu: no floor plane or TF, step skipped", step_ + 1);
  }
  ++step_;
  next_step();
}

bool Search::register_result(const Detect::Result & r, ViewKind view, bool detect_bins)
{
  const auto tf = robot_.lookup(robot_.map_frame(), r.header.frame_id, rclcpp::Time(r.header.stamp));
  if (r.floor_valid && tf) {  // F12 for this angle otherwise: skip it (docs 7)
    if (view_cb_ && view != ViewKind::None) {
      view_cb_(*tf, view);
    }
    const auto robot = robot_.pose();
    for (const auto & d : r.detections) {
      const auto p = floor_to_map(d.position, d.yaw, r.floor_plane, *tf);
      if (!p) {
        continue;
      }
      if (d.object_class == "bin_tag") {  // AprilTag at a bin centre: decides the bin material
        if (targets_.confirm_bin_tag(d.tag_id, Pose2D{p->x, p->y, p->yaw})) {
          ++bins_seen_;
        }
        continue;
      }
      if (d.object_class.rfind("bin_", 0) == 0) {
        if (detect_bins) {
          // Face the bin from where the robot stands now.
          const double yaw = robot ? std::atan2(p->y - robot->y, p->x - robot->x) : 0.0;
          targets_.add_bin(d.object_class.substr(4), Pose2D{p->x, p->y, yaw});
          ++bins_seen_;
        }
        continue;
      }
      Sighting s;
      s.object_class = d.object_class;
      s.posture = d.posture;
      s.x = p->x;
      s.y = p->y;
      s.yaw = p->yaw;
      s.height = d.height;
      s.confidence = d.confidence;
      s.partial = d.partial;
      targets_.add_sighting(s);
      ++objects_seen_;
      if (std::find(found_.begin(), found_.end(), d.object_class) == found_.end()) {
        found_.push_back(d.object_class);
      }
    }
    return true;
  }
  return false;
}

void Search::finish()
{
  if (valid_steps_ == 0) {
    report(make_fault(FaultCode::F12_CAMERA_POSE_INVALID, "no floor plane in any step"), -1);
    return;
  }
  if (objects_seen_ == 0 && bins_seen_ == 0) {
    report(make_fault(FaultCode::F10_NOTHING_FOUND, ""), -1);
    return;
  }
  const bool holding = targets_.held_object() >= 0;
  const bool usable = (!holding && targets_.has_pickable_object()) ||
    (holding && targets_.knows_bin_for_held_object());
  const int32_t unclear = targets_.unclear_object();
  if (!usable && unclear >= 0) {
    report(make_fault(FaultCode::F11_CLASS_UNCLEAR, "object " + std::to_string(unclear)), unclear);
    return;
  }
  report(FaultCode(), -1);
}

void Search::report(const FaultCode & fault, int32_t object_id)
{
  if (!running_) {
    return;
  }
  running_ = false;
  Event e;
  e.type = EventType::SearchResult;
  e.module = Module::Search;
  e.request_id = request_id_;
  e.fault = fault;
  e.object_id = object_id;
  sink_(e);
}

void Search::error(const std::string & detail)
{
  if (!running_) {
    return;
  }
  running_ = false;
  Event e;
  e.type = EventType::Error;
  e.module = Module::Search;
  e.request_id = request_id_;
  e.detail = detail;
  sink_(e);
}

}  // namespace logicat_mission
