#include "logicat_mission/tasks/search.hpp"

#include <algorithm>
#include <cmath>

#include "logicat_interfaces/msg/floor_object.hpp"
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

Search::Search(rclcpp::Node & node, EventSink sink, RobotState & robot, ArmMotion & arm, TargetPlanner & targets,
  PlanningIO & io)
: node_(node), sink_(std::move(sink)), robot_(robot), arm_(arm), targets_(targets), io_(io)
{
  angles_ = degrees_param(node_, "search.joint1_angles_deg", {-60.0, -30.0, 0.0, 30.0, 60.0});
  narrow_angles_ = degrees_param(node_, "search.narrow_angles_deg", {-15.0, 0.0, 15.0});
  bin_angles_ = degrees_param(node_, "search.bin_look_angles_deg", {-30.0, 0.0, 30.0});
  tag_look_observe_ = node_.declare_parameter("search.tag_look_observe", tag_look_observe_);
  settle_ = node_.declare_parameter("search.settle", settle_);
  frames_ = static_cast<int>(node_.declare_parameter("search.frames", static_cast<int64_t>(frames_)));
  bin_half_depth_ = node_.declare_parameter("search.bin_zone_half_depth", bin_half_depth_);
  bin_half_width_ = node_.declare_parameter("search.bin_zone_half_width", bin_half_width_);
  bin_zone_margin_ = node_.declare_parameter("search.bin_zone_margin", bin_zone_margin_);
  persist_min_ = node_.declare_parameter("search.persist_min", persist_min_);
  persist_radius_ = node_.declare_parameter("search.persist_radius", persist_radius_);
  persist_forget_ = node_.declare_parameter("search.persist_forget", persist_forget_);
  plane_limits_.max_tilt =
    shared_param(node_, "perception.plane_max_tilt_deg", plane_limits_.max_tilt * 180.0 / M_PI) * M_PI / 180.0;
  plane_limits_.max_height_error =
    shared_param(node_, "perception.plane_max_height_error", plane_limits_.max_height_error);
}

void Search::start(uint64_t request_id, bool detect_bins, ScanMode mode)
{
  cancel();
  request_id_ = request_id;
  running_ = true;
  detect_bins_ = detect_bins;
  plan_.clear();
  if (mode == ScanMode::TagOnly) {
    // In front of a bin (bin-front waypoint): observe pose (camera 57 deg down) when the waypoint is close, where the
    // tag drops out of bin_look_pose's view (search.tag_look_observe, 2026-12-11)
    plan_.push_back(Step{0.0, !tag_look_observe_});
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
  io_.cancel_detect(detect_token_);
  io_.cancel_after(settle_token_);
}

void Search::next_step()
{
  const uint64_t id = request_id_;
  if (step_ >= plan_.size()) {
    // Back to the drive pose before reporting; the next state drives.
    arm_.to_pose("drive", [this, id](bool ok, const std::string & why) {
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
      io_.cancel_after(settle_token_);
      settle_token_ = io_.after(settle_, [this, id]() {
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
  detect_token_ = io_.detect(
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
    const auto pc = check_floor_plane(r.floor_plane, *tf, plane_limits_.max_tilt, plane_limits_.max_height_error);
    const bool plane_ok = plane_limits_.max_tilt <= 0.0 || pc.ok;
    if (!plane_ok) {
      // The fit took something else for the floor (a bin's wall or floor in the bin-look view): the objects were cut
      // against that plane, drop them; AprilTags go to the map by TF.
      RCLCPP_WARN(node_.get_logger(), "floor plane %.0f deg / %.2f m off TF: tags placed by TF, the objects of this "
        "view dropped", pc.tilt * 180.0 / M_PI, pc.height_error);
    }
    int wall_unknowns = 0;
    int bin_zone = 0;
    int partial = 0;
    int waiting = 0;
    const double stamp = rclcpp::Time(r.header.stamp).seconds();
    for (const auto & d : r.detections) {
      if (!plane_ok && d.object_class != "bin_tag") {
        continue;
      }
      const auto p = plane_ok ? floor_to_map(d.position, d.yaw, r.floor_plane, *tf) :
        std::optional<FloorPoint>(tf_to_map(d.position, d.yaw, *tf));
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
      if (d.object_class == logicat_interfaces::msg::FloorObject::CLASS_UNKNOWN && wall_check_ && wall_check_(p->x, p->y)) {
        ++wall_unknowns;   // the foot of a wall or box
        continue;
      }
      if (d.partial) {
        ++partial;         // cut by the image border: its position is not where the object is (user 2026-12-11)
        continue;
      }
      if (in_bin_zone(p->x, p->y)) {
        ++bin_zone;        // a bin wall or rim, whatever class it got
        continue;
      }
      if (!persisted(p->x, p->y, stamp)) {
        ++waiting;         // seen here for less than persist_min so far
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
    if (wall_unknowns > 0) {
      RCLCPP_INFO(node_.get_logger(), "%d unknown object(s) at a wall or box not recorded", wall_unknowns);
    }
    if (partial > 0 || bin_zone > 0 || waiting > 0) {
      RCLCPP_INFO(node_.get_logger(), "not recorded: %d partial (image border), %d inside a bin zone, %d not seen "
        "for %.1f s yet", partial, bin_zone, waiting, persist_min_);
    }
    return true;
  }
  return false;
}

bool Search::in_bin_zone(double x, double y) const
{
  for (const auto & b : targets_.all_bins()) {
    const auto & q = b.pose.pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double dx = x - b.pose.pose.position.x;
    const double dy = y - b.pose.pose.position.y;
    const double along = dx * std::cos(yaw) + dy * std::sin(yaw);
    const double across = -dx * std::sin(yaw) + dy * std::cos(yaw);
    if (std::abs(along) <= bin_half_depth_ + bin_zone_margin_ && std::abs(across) <= bin_half_width_ + bin_zone_margin_) {
      return true;
    }
  }
  return false;
}

bool Search::persisted(double x, double y, double stamp)
{
  if (persist_min_ <= 0.0) {
    return true;
  }
  pending_.erase(std::remove_if(pending_.begin(), pending_.end(),
    [&](const Pending & c) {return stamp - c.last > persist_forget_;}), pending_.end());
  for (auto & c : pending_) {
    if (std::hypot(c.x - x, c.y - y) <= persist_radius_) {
      c.last = std::max(c.last, stamp);
      c.x = 0.5 * (c.x + x);
      c.y = 0.5 * (c.y + y);
      return c.last - c.first >= persist_min_;
    }
  }
  pending_.push_back({x, y, stamp, stamp});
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
