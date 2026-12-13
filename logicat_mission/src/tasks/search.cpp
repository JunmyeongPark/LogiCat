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
  high_angles_ = degrees_param(node_, "search.high_look_angles_deg", std::vector<double>{});
  sweep_ = node_.declare_parameter("search.sweep", sweep_);
  sweep_tail_max_ = node_.declare_parameter("search.sweep_tail_max", sweep_tail_max_);
  sweep_slow_ = node_.declare_parameter("search.sweep_slow", sweep_slow_);
  recheck_partial_ = static_cast<int>(node_.declare_parameter("search.recheck_partial",
    static_cast<int64_t>(recheck_partial_)));
  recheck_max_px_ = node_.declare_parameter("search.recheck_max_px", recheck_max_px_);
  settle_ = node_.declare_parameter("search.settle", settle_);
  frames_ = static_cast<int>(node_.declare_parameter("search.frames", static_cast<int64_t>(frames_)));
  bin_half_depth_ = node_.declare_parameter("search.bin_zone_half_depth", bin_half_depth_);
  bin_half_width_ = node_.declare_parameter("search.bin_zone_half_width", bin_half_width_);
  bin_zone_margin_ = node_.declare_parameter("search.bin_zone_margin", bin_zone_margin_);
  bin_row_zone_ = node_.declare_parameter("search.bin_row_zone", bin_row_zone_);
  bin_zone_front_ = node_.declare_parameter("search.bin_zone_front", bin_zone_front_);
  // also read by planning_master (K16): declared once on the node
  stop_on_object_ = node_.has_parameter("search.pick_on_sight") ?
    node_.get_parameter("search.pick_on_sight").as_bool() :
    node_.declare_parameter("search.pick_on_sight", stop_on_object_);
  persist_min_ = node_.declare_parameter("search.persist_min", persist_min_);
  persist_partial_only_ = node_.declare_parameter("search.persist_partial_only", persist_partial_only_);
  reject_unknown_ = node_.declare_parameter("search.reject_unknown", reject_unknown_);
  reject_radius_ = node_.declare_parameter("search.reject_radius", reject_radius_);
  remember_unknown_ = node_.declare_parameter("search.remember_unknown", remember_unknown_);
  recheck_known_radius_ = node_.declare_parameter("search.recheck_known_radius", recheck_known_radius_);
  edge_candidates_on_ = node_.declare_parameter("search.edge_candidates", edge_candidates_on_);
  edge_recheck_range_ = node_.declare_parameter("search.edge_recheck_range", edge_recheck_range_);
  mark_valid_only_ = node_.declare_parameter("search.mark_valid_views_only", mark_valid_only_);
  persist_radius_ = node_.declare_parameter("search.persist_radius", persist_radius_);
  persist_forget_ = node_.declare_parameter("search.persist_forget", persist_forget_);
  plane_limits_.max_tilt =
    shared_param(node_, "perception.plane_max_tilt_deg", plane_limits_.max_tilt * 180.0 / M_PI) * M_PI / 180.0;
  plane_limits_.max_height_error =
    shared_param(node_, "perception.plane_max_height_error", plane_limits_.max_height_error);
}

void Search::start(uint64_t request_id, bool detect_bins, ScanMode mode, double tag_joint1)
{
  cancel();
  request_id_ = request_id;
  running_ = true;
  detect_bins_ = detect_bins;
  plan_.clear();
  rechecks_ = 0;
  tag_only_ = mode == ScanMode::TagOnly;
  if (mode == ScanMode::TagOnly) {
    // In front of a bin (bin-front waypoint): observe pose (camera 57 deg down) when the waypoint is close, where the
    // tag drops out of bin_look_pose's view (search.tag_look_observe, 2026-12-11)
    plan_.push_back(Step{tag_joint1, !tag_look_observe_});
  } else if (sweep_ && mode == ScanMode::Full) {
    plan_sweep(angles_, false);
    if (!high_angles_.empty()) {
      plan_sweep(high_angles_, true);
    }
    if (detect_bins) {
      for (double a : bin_angles_) {
        plan_.push_back(Step{a, true});
      }
    }
  } else {
    size_t skipped = 0;
    double best_a = 0.0, best_area = -1.0;
    for (double a : mode == ScanMode::Narrow ? narrow_angles_ : angles_) {
      if (step_filter_) {
        const double area = step_filter_(a, false);
        if (area > best_area) {
          best_area = area;
          best_a = a;
        }
        if (area < step_min_area_) {
          ++skipped;
          continue;
        }
      }
      plan_.push_back(Step{a, false});
    }
    if (plan_.empty() && best_area >= 0.0) {
      plan_.push_back(Step{best_a, false});   // never none: the view with the most unseen floor
      --skipped;
    }
    if (detect_bins && mode == ScanMode::Full) {
      for (double a : bin_angles_) {
        plan_.push_back(Step{a, true});
      }
    }
    // Raised looks (search.high_look_angles_deg): not where a bin-look step already turns, nor where its view would
    // show too little unseen floor (only with its polygon known; the filter returns < 0 otherwise).
    for (double a : mode == ScanMode::Full ? high_angles_ : std::vector<double>{}) {
      const bool planned = std::any_of(plan_.begin(), plan_.end(),
          [a](const Step & s) {return s.bin_look && std::abs(s.joint1 - a) < 0.15;});
      if (planned) {
        continue;
      }
      if (step_filter_) {
        const double area = step_filter_(a, true);
        if (area >= 0.0 && area < step_min_area_) {
          ++skipped;
          continue;
        }
      }
      plan_.push_back(Step{a, true});
    }
    if (!high_angles_.empty() && mode == ScanMode::Full) {
      // each raised look right after the observation step at the nearest joint1 (fewer joint1 sweeps)
      std::stable_sort(plan_.begin(), plan_.end(), [](const Step & x, const Step & y) {return x.joint1 < y.joint1;});
    }
    if (skipped > 0) {
      RCLCPP_INFO(node_.get_logger(), "search: %zu scan step(s) skipped, their view is already seen", skipped);
    }
  }
  step_ = 0;
  sweeping_ = false;
  sweep_detecting_ = false;
  valid_steps_ = 0;
  objects_seen_ = 0;
  decided_seen_ = 0;
  bins_seen_ = 0;
  found_.clear();
  RCLCPP_INFO(node_.get_logger(), "search: %zu steps%s", plan_.size(), detect_bins ? ", bins too" : "");
  next_step();
}

void Search::plan_sweep(const std::vector<double> & angles, bool high)
{
  // keep the angles whose view still shows unseen floor (skip_seen_min_area); none kept: the best one alone
  std::vector<double> kept;
  double best_a = 0.0, best_area = -2.0;
  for (double a : angles) {
    const double area = step_filter_ ? step_filter_(a, high) : -1.0;
    if (area > best_area) {
      best_area = area;
      best_a = a;
    }
    if (area < 0.0 || area >= step_min_area_) {
      kept.push_back(a);
    }
  }
  if (kept.empty()) {
    if (angles.empty() || (high && !plan_.empty())) {
      RCLCPP_INFO(node_.get_logger(), "search: %s sweep skipped, its view is already seen", high ? "raised" : "low");
      return;
    }
    kept.push_back(best_a);
  }
  const auto [lo, hi] = std::minmax_element(kept.begin(), kept.end());
  // start at the end nearer to where the arm is (the last step's end, else straight ahead)
  const double from_j1 = plan_.empty() ? 0.0 : (plan_.back().sweep ? plan_.back().sweep_end : plan_.back().joint1);
  const bool up = std::abs(*lo - from_j1) <= std::abs(*hi - from_j1);
  Step s{up ? *lo : *hi, high};
  s.sweep = *hi - *lo > 1e-3;
  s.sweep_end = up ? *hi : *lo;
  plan_.push_back(s);
  RCLCPP_INFO(node_.get_logger(), "search: %s sweep joint1 %.0f -> %.0f deg", high ? "raised" : "low",
    s.joint1 * 180.0 / M_PI, s.sweep_end * 180.0 / M_PI);
}

void Search::start_sweep()
{
  const uint64_t id = request_id_;
  const auto step = plan_[step_];
  sweeping_ = true;
  sweep_done_at_ = 0.0;
  auto done = [this, id](bool ok, const std::string & why) {
      if (id != request_id_ || !running_) {
        return;
      }
      if (!ok) {
        error("arm sweep: " + why);
        return;
      }
      sweep_done_at_ = node_.now().seconds();
      if (!sweep_detecting_) {
        sweeping_ = false;
        ++step_;
        next_step();
      }
    };
  if (step.bin_look) {
    sweep_slow_ ? arm_.look_for_bins_slow(step.sweep_end, done) : arm_.look_for_bins(step.sweep_end, done);
  } else {
    sweep_slow_ ? arm_.observe_slow(step.sweep_end, done) : arm_.observe(step.sweep_end, done);
  }
  sweep_detecting_ = true;
  detect();
}

void Search::cancel()
{
  if (running_) {
    arm_.cancel();
  }
  running_ = false;
  sweeping_ = false;
  sweep_detecting_ = false;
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
      if (plan_[step_].sweep) {
        start_sweep();   // no settle: the sweep detects while moving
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
  g.frames = static_cast<uint8_t>(plan_[step_].sweep ? 1 : frames_);   // one frame while the arm turns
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
  const ViewKind view = !plan_[step_].bin_look ? ViewKind::Observe : high_view_ ? ViewKind::High : ViewKind::None;
  if (plan_[step_].sweep) {
    // Objects cut by the image border are collected as stopped re-looks right after this sweep (recheck_partial),
    // turned from where joint1 was when the frame was taken (user 2026-12-13: 220 cut sightings, never re-looked).
    if (register_result(r, view, detect_bins_)) {
      ++valid_steps_;
      if (const auto j1 = joint1_at(r)) {
        add_rechecks(r, *j1);
      }
    }
    if (stop_on_object_ && decided_seen_ > 0 && !tag_only_) {
      RCLCPP_INFO(node_.get_logger(), "search: object recorded, rest of the sweep skipped (pick it)");
      arm_.cancel();
      plan_.resize(step_ + 1);
      sweeping_ = false;
    }
    if (sweeping_ && sweep_done_at_ > 0.0) {
      // the move has ended: on until a frame from after that (late frames)
      const double frame = rclcpp::Time(r.header.stamp).seconds();
      sweeping_ = frame < sweep_done_at_ && node_.now().seconds() - sweep_done_at_ < sweep_tail_max_;
    }
    if (sweeping_) {
      detect();
      return;
    }
    sweep_detecting_ = false;
    ++step_;
    next_step();
    return;
  }
  if (register_result(r, view, detect_bins_)) {
    ++valid_steps_;
    add_rechecks(r);
    if (stop_on_object_ && decided_seen_ > 0 && !tag_only_ && step_ + 1 < plan_.size()) {
      RCLCPP_INFO(node_.get_logger(), "search: object recorded, rest of the scan skipped (pick it)");
      plan_.resize(step_ + 1);
    }
  } else {
    RCLCPP_WARN(node_.get_logger(), "search step %zu: no floor plane or TF, step skipped", step_ + 1);
  }
  ++step_;
  next_step();
}

std::optional<double> Search::joint1_at(const Detect::Result & r) const
{
  // camera optical axis (z) in the base frame at the image time: its heading is joint1 (the arm turns the camera)
  const auto tf = robot_.lookup(robot_.base_frame(), r.header.frame_id, rclcpp::Time(r.header.stamp));
  if (!tf) {
    return std::nullopt;
  }
  const auto & q = tf->transform.rotation;
  const double zx = 2.0 * (q.x * q.z + q.w * q.y);
  const double zy = 2.0 * (q.y * q.z - q.w * q.x);
  if (std::hypot(zx, zy) < 1e-3) {
    return std::nullopt;
  }
  return std::atan2(zy, zx);
}

void Search::add_rechecks(const Detect::Result & r, double joint1)
{
  if (recheck_partial_ <= 0 || tag_only_ || plan_[step_].recheck) {
    return;
  }
  const double j1 = std::isnan(joint1) ? plan_[step_].joint1 : joint1;
  for (size_t idx : recheck_idx_) {
    if (rechecks_ >= recheck_partial_) {
      return;
    }
    if (idx >= r.detections.size()) {
      continue;
    }
    const auto & d = r.detections[idx];
    if (d.object_class.rfind("bin", 0) == 0 || d.position.z <= 0.05) {
      continue;
    }
    const double area = static_cast<double>(d.bbox[2] - d.bbox[0]) * static_cast<double>(d.bbox[3] - d.bbox[1]);
    if (area > recheck_max_px_) {
      continue;   // a wall or partition
    }
    // camera optical frame: x right, y down, z forward; joint1 turns the arm left for positive angles
    const double h = std::atan2(d.position.x, d.position.z);
    const double v = std::atan2(d.position.y, d.position.z);
    const double turn = std::clamp(j1 - h, -1.5, 1.5);
    const bool raise = v < -12.0 * M_PI / 180.0;   // cut at the top edge: the raised pose looks ~12 deg higher
    bool planned = false;
    for (size_t k = step_ + 1; k < plan_.size(); ++k) {
      planned = planned || (plan_[k].bin_look == raise && std::abs(plan_[k].joint1 - turn) < 0.15);
    }
    if (planned) {
      continue;
    }
    ++rechecks_;
    plan_.insert(plan_.begin() + static_cast<std::ptrdiff_t>(step_ + 1), Step{turn, raise, true});
    RCLCPP_INFO(node_.get_logger(), "search: %s %s (%+.0f / %+.0f deg): look again at joint1 "
      "%.0f deg%s", d.object_class.c_str(), d.partial ? "cut by the image border" : "seen once (not yet persisted)",
      h * 180.0 / M_PI, v * 180.0 / M_PI, turn * 180.0 / M_PI,
      raise ? ", camera raised" : "");
  }
}

bool Search::register_result(const Detect::Result & r, ViewKind view, bool detect_bins)
{
  const auto tf = robot_.lookup(robot_.map_frame(), r.header.frame_id, rclcpp::Time(r.header.stamp));
  if (r.floor_valid && tf) {  // F12 for this angle otherwise: skip it (docs 7)
    const auto robot = robot_.pose();
    const auto pc = check_floor_plane(r.floor_plane, *tf, plane_limits_.max_tilt, plane_limits_.max_height_error);
    const bool plane_ok = plane_limits_.max_tilt <= 0.0 || pc.ok;
    if (view_cb_ && view != ViewKind::None && (plane_ok || !mark_valid_only_)) {
      view_cb_(*tf, view);
    }
    if (!plane_ok) {
      // The fit took something else for the floor (a bin's wall or floor in the bin-look view): the objects were cut
      // against that plane, drop them; AprilTags go to the map by TF.
      RCLCPP_WARN(node_.get_logger(), "floor plane %.0f deg / %.2f m off TF: tags placed by TF, the objects of this "
        "view dropped", pc.tilt * 180.0 / M_PI, pc.height_error);
    }
    int wall_unknowns = 0;
    int map_wall = 0;
    int bin_zone = 0;
    int partial = 0;
    int waiting = 0;
    const double stamp = rclcpp::Time(r.header.stamp).seconds();
    std::vector<std::pair<double, double>> seen;   // everything in this view, recorded or not (check_unseen)
    recheck_idx_.clear();
    for (const auto & d : r.detections) {
      const size_t idx = static_cast<size_t>(&d - r.detections.data());
      if (!plane_ok && d.object_class != "bin_tag") {
        continue;
      }
      const auto p = plane_ok ? floor_to_map(d.position, d.yaw, r.floor_plane, *tf) :
        std::optional<FloorPoint>(tf_to_map(d.position, d.yaw, *tf));
      if (!p) {
        continue;
      }
      seen.emplace_back(p->x, p->y);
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
      if (d.object_class == logicat_interfaces::msg::FloorObject::CLASS_UNKNOWN && rejected(p->x, p->y)) {
        continue;          // "no object" remembered here: blocks unknowns only, a decided class always counts
      }
      // Inside the bin strip before anything else (user 2026-12-13: a partial in bin 0 started re-looks / candidates)
      if (in_bin_zone(p->x, p->y)) {
        ++bin_zone;        // a bin wall or rim, whatever class it got
        continue;
      }
      if (at_map_wall(p->x, p->y)) {
        ++map_wall;        // the foot of a map wall, whatever class it got
        continue;
      }
      const bool at_wall = wall_check_ && wall_check_(p->x, p->y);
      if (d.partial) {
        ++partial;         // cut by the image border: its position is not where the object is (user 2026-12-11)
        const bool decided_class = d.object_class == logicat_interfaces::msg::FloorObject::CLASS_CAN ||
          d.object_class == logicat_interfaces::msg::FloorObject::CLASS_BOTTLE ||
          d.object_class == logicat_interfaces::msg::FloorObject::CLASS_CARTON;
        const bool far = robot && std::hypot(p->x - robot->x, p->y - robot->y) > edge_recheck_range_;
        if (edge_candidates_on_ && decided_class && far && !at_wall && !in_bin_zone(p->x, p->y)) {
          edge_candidates_.emplace_back(p->x, p->y);   // go there and look (planning_master)
        } else if (!at_wall && !near_recorded(p->x, p->y)) {   // a recorded object cut again: no re-look
          recheck_idx_.push_back(idx);
        }
        continue;
      }
      if (reject_unknown_ && d.object_class == logicat_interfaces::msg::FloorObject::CLASS_UNKNOWN) {
        // "unknown" comes from the depth side (size outside the class range, or no fitted shape): the VLM always names
        // a class. Ignore the sighting, but remember nothing (user 2026-12-13 16:5x: ignore depth, not the VLM)
        if (remember_unknown_) {
          rejected_.push_back({p->x, p->y, reject_radius_});
          targets_.remove_unknown_near(p->x, p->y, reject_radius_ + 0.05);
          RCLCPP_INFO(node_.get_logger(), "no object by the VLM at (%.2f, %.2f): not recorded, remembered", p->x, p->y);
        } else {
          RCLCPP_INFO(node_.get_logger(), "unknown by depth at (%.2f, %.2f): not recorded", p->x, p->y);
        }
        continue;
      }
      // A re-look at an object cut by the image border is its second sighting (the cut view was the first): no 1 s wait
      const bool recheck_view = running_ && view != ViewKind::Drive && step_ < plan_.size() && plan_[step_].recheck;
      const bool whole_decided = persist_partial_only_ && d.object_class !=
        logicat_interfaces::msg::FloorObject::CLASS_UNKNOWN;
      if (!recheck_view && !whole_decided && !persisted(p->x, p->y, stamp)) {
        ++waiting;         // seen here for less than persist_min so far
        if (!at_wall) {
          recheck_idx_.push_back(idx);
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
      if ((s.object_class == logicat_interfaces::msg::FloorObject::CLASS_CAN ||
        s.object_class == logicat_interfaces::msg::FloorObject::CLASS_BOTTLE ||
        s.object_class == logicat_interfaces::msg::FloorObject::CLASS_CARTON) && !s.partial)
      {
        ++decided_seen_;
      }
      if (std::find(found_.begin(), found_.end(), d.object_class) == found_.end()) {
        found_.push_back(d.object_class);
      }
    }
    if (wall_unknowns > 0) {
      RCLCPP_INFO(node_.get_logger(), "%d unknown object(s) at a wall or box not recorded", wall_unknowns);
    }
    if (map_wall > 0) {
      RCLCPP_INFO(node_.get_logger(), "%d sighting(s) at a map wall not recorded", map_wall);
    }
    // Recorded objects that must show up in this view but did not (false detections, or moved away): removed after
    // a few such views (user 2026-12-12). Only with the floor plane trusted and the camera view known (coverage).
    if (plane_ok && view != ViewKind::None) {
      targets_.check_unseen(seen, stamp);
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
  const auto & bins = targets_.all_bins();
  if (bin_row_zone_ && !bins.empty()) {
    // One strip in the first bin's frame: across from the leftmost to the rightmost bin, along within each bin's depth
    const auto & q0 = bins.front().pose.pose.orientation;
    const double yaw = std::atan2(2.0 * (q0.w * q0.z + q0.x * q0.y), 1.0 - 2.0 * (q0.y * q0.y + q0.z * q0.z));
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    double a_min = 1e9, a_max = -1e9, c_min = 1e9, c_max = -1e9;
    for (const auto & b : bins) {
      const double bx = b.pose.pose.position.x;
      const double by = b.pose.pose.position.y;
      const double along = bx * c + by * s;
      const double across = -bx * s + by * c;
      a_min = std::min(a_min, along);
      a_max = std::max(a_max, along);
      c_min = std::min(c_min, across);
      c_max = std::max(c_max, across);
    }
    const double along = x * c + y * s;
    const double across = -x * s + y * c;
    const double m = bin_zone_margin_;
    return along >= a_min - bin_half_depth_ - m - bin_zone_front_ && along <= a_max + bin_half_depth_ + m &&
           across >= c_min - bin_half_width_ - m && across <= c_max + bin_half_width_ + m;
  }
  for (const auto & b : bins) {
    const auto & q = b.pose.pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double dx = x - b.pose.pose.position.x;
    const double dy = y - b.pose.pose.position.y;
    const double along = dx * std::cos(yaw) + dy * std::sin(yaw);
    const double across = -dx * std::sin(yaw) + dy * std::cos(yaw);
    if (along >= -bin_half_depth_ - bin_zone_margin_ - bin_zone_front_ && along <= bin_half_depth_ + bin_zone_margin_ &&
      std::abs(across) <= bin_half_width_ + bin_zone_margin_)
    {
      return true;
    }
  }
  return false;
}

// A recorded floor object within search.recheck_known_radius: a cut sighting there is that object, no re-look
// (user 2026-12-13 16:5x: object 2 cut at every start -> stop, look, replan, back up, again and again)
bool Search::near_recorded(double x, double y) const
{
  for (const auto & o : targets_.floor_objects()) {
    if (std::hypot(o.x - x, o.y - y) <= recheck_known_radius_) {
      return true;
    }
  }
  return false;
}

bool Search::rejected(double x, double y) const
{
  for (const auto & a : rejected_) {
    if (std::hypot(a.x - x, a.y - y) <= a.r) {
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

std::optional<std::pair<double, bool>> Search::drive_relook(const Detect::Result & r) const
{
  const auto j = joint1_at(r);
  const double j1 = j ? *j : 0.0;
  for (size_t idx : recheck_idx_) {
    if (idx >= r.detections.size()) {
      continue;
    }
    const auto & d = r.detections[idx];
    if (!d.partial || d.object_class.rfind("bin", 0) == 0 || d.position.z <= 0.05) {
      continue;
    }
    const double area = static_cast<double>(d.bbox[2] - d.bbox[0]) * static_cast<double>(d.bbox[3] - d.bbox[1]);
    if (area > recheck_max_px_) {
      continue;   // a wall or partition
    }
    const double h = std::atan2(d.position.x, d.position.z);
    const double v = std::atan2(d.position.y, d.position.z);
    return std::make_pair(std::clamp(j1 - h, -1.5, 1.5), v < -12.0 * M_PI / 180.0);
  }
  return std::nullopt;
}

void Search::start_relook(uint64_t request_id, double joint1, bool raise, std::function<void()> done)
{
  cancel();
  request_id_ = request_id;
  running_ = true;
  detect_bins_ = false;
  tag_only_ = true;     // no further re-looks from this one
  plan_.clear();
  Step s;
  s.joint1 = joint1;
  s.bin_look = raise;
  s.recheck = true;
  plan_.push_back(s);
  rechecks_ = 0;
  step_ = 0;
  valid_steps_ = 0;
  objects_seen_ = 0;
  decided_seen_ = 0;
  bins_seen_ = 0;
  found_.clear();
  relook_done_ = std::move(done);
  RCLCPP_INFO(node_.get_logger(), "search: stopped to look again at joint1 %.0f deg%s", joint1 * 180.0 / M_PI,
    raise ? ", camera raised" : "");
  next_step();
}

void Search::finish()
{
  if (relook_done_) {
    running_ = false;
    auto f = std::move(relook_done_);
    relook_done_ = nullptr;
    f();
    return;
  }
  ++scans_done_;
  last_scan_pose_ = robot_.pose();
  if (plan_.empty()) {   // every step skipped (step filter: all already seen): nothing new to find here
    report(make_fault(FaultCode::F10_NOTHING_FOUND, "all scan steps already seen"), -1);
    return;
  }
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
  if (relook_done_) {
    RCLCPP_WARN(node_.get_logger(), "search: look again failed (%s)", detail.c_str());
    running_ = false;
    auto f = std::move(relook_done_);
    relook_done_ = nullptr;
    f();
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
