#include "logicat_mission/planning/target_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <tuple>


namespace logicat_mission
{

namespace
{
bool known_class(const std::string & c)
{
  return c == FloorObject::CLASS_CAN || c == FloorObject::CLASS_BOTTLE || c == FloorObject::CLASS_CARTON;
}

double wrap(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}
}  // namespace

TargetPlanner::TargetPlanner(rclcpp::Node & node, RobotState & robot)
: node_(node), robot_(robot)
{
  reach_x_ = node_.declare_parameter("target_planner.reach_x", reach_x_);
  lying_along_axis_ = node_.declare_parameter("target_planner.lying_along_axis", lying_along_axis_);
  {
    const auto deg = node_.declare_parameter("target_planner.lying_axis_offsets_deg", std::vector<double>{0.0});
    lying_axis_offsets_.clear();
    for (const double d : deg) {
      lying_axis_offsets_.push_back(d * M_PI / 180.0);
    }
    if (lying_axis_offsets_.empty()) {
      lying_axis_offsets_ = {0.0};
    }
    std::stable_sort(lying_axis_offsets_.begin(), lying_axis_offsets_.end(),
      [](double a, double b) {return std::abs(a) < std::abs(b);});
  }
  bin_distance_ = node_.declare_parameter("target_planner.bin_distance", bin_distance_);
  infer_last_bin_ = node_.declare_parameter("target_planner.infer_last_bin", infer_last_bin_);
  bin_view_angles_ = node_.declare_parameter("target_planner.bin_view_angles", bin_view_angles_);
  if (bin_view_angles_.empty()) {
    bin_view_angles_ = {0.0};
  }
  bin_view_step_ = node_.declare_parameter("target_planner.bin_view_step", bin_view_step_);
  aim_arm_at_bins_ = node_.declare_parameter("target_planner.aim_arm_at_bins", aim_arm_at_bins_);
  bin_keep_heading_ = node_.declare_parameter("target_planner.bin_keep_heading_deg", 0.0) * M_PI / 180.0;
  bins_on_wall_ = node_.declare_parameter("target_planner.bins_on_wall", bins_on_wall_);
  arm_axis_x_ = node_.declare_parameter("target_planner.arm_axis_x", arm_axis_x_);
  joint1_max_ = node_.declare_parameter("target_planner.joint1_max", joint1_max_);
  {
    const auto s = node_.declare_parameter("target_planner.bin_side_stops", std::vector<double>{});
    for (size_t i = 0; i + 3 < s.size(); i += 4) {
      side_stops_[static_cast<int32_t>(s[i])] = Pose2D{s[i + 1], s[i + 2], s[i + 3] * M_PI / 180.0};
    }
    if (s.size() % 4 != 0) {
      RCLCPP_WARN(node_.get_logger(), "target_planner.bin_side_stops: %zu values, not bin, x, y, yaw_deg groups", s.size());
    }
  }
  forget_unseen_ = node_.declare_parameter("target_planner.forget_unseen", forget_unseen_);
  unseen_misses_ = static_cast<int>(node_.declare_parameter("target_planner.unseen_misses",
    static_cast<int64_t>(unseen_misses_)));
  unseen_time_ = node_.declare_parameter("target_planner.unseen_time", unseen_time_);
  unseen_margin_ = node_.declare_parameter("target_planner.unseen_margin", unseen_margin_);
  unseen_match_ = node_.declare_parameter("target_planner.unseen_match", unseen_match_);
  unseen_range_ = node_.declare_parameter("target_planner.unseen_range", unseen_range_);
  unseen_shadow_ = node_.declare_parameter("target_planner.unseen_shadow", unseen_shadow_);
  for (const auto i : node_.declare_parameter("target_planner.bin_read", std::vector<int64_t>{})) {
    bin_read_.insert(static_cast<int32_t>(i));
  }
  if (!infer_last_bin_ && !bin_read_.empty()) {
    // bin_read leaves bins to be inferred, infer_last_bin false forbids it: the run could only end in F30. Every bin
    // is read (2026-12-12: sim p3 with mission.yaml's bin_read [1, 2] and infer_last_bin false).
    RCLCPP_WARN(node_.get_logger(), "target_planner.infer_last_bin is false: bin_read ignored, every bin shows its tag");
    bin_read_.clear();
  }
  unknown_objects_block_ = node_.declare_parameter("target_planner.unknown_objects_block", unknown_objects_block_);
  lost_objects_block_ = node_.declare_parameter("target_planner.lost_objects_block", lost_objects_block_);
  merge_distance_ = node_.declare_parameter("target_planner.merge_distance", merge_distance_);
  same_spot_ = node_.declare_parameter("target_planner.same_spot", same_spot_);
  confirm_confidence_ = node_.declare_parameter("target_planner.confirm_confidence", confirm_confidence_);
  obstacle_radius_ = node_.declare_parameter("target_planner.obstacle_radius", obstacle_radius_);
  active_obstacle_radius_ =
    node_.declare_parameter("target_planner.active_obstacle_radius", active_obstacle_radius_);
  const auto deg = node_.declare_parameter(
    "target_planner.approach_variants_deg",
    std::vector<double>{0.0, 30.0, -30.0, 60.0, -60.0, 90.0, -90.0, 180.0});
  for (double d : deg) {
    variants_.push_back(d * M_PI / 180.0);
  }
  // Lying objects: only these turns from the long axis (user 2026-12-13: a blocked path moved the approach 60 deg off
  // the axis). Empty (default) = approach_variants_deg as for any target.
  for (double d : node_.declare_parameter("target_planner.lying_variants_deg", std::vector<double>{})) {
    lying_variants_.push_back(d * M_PI / 180.0);
  }
  if (variants_.empty()) {
    variants_.push_back(0.0);
  }
  approach_turn_ = node_.declare_parameter("target_planner.approach_turn_deg", approach_turn_ * 180.0 / M_PI) *
    M_PI / 180.0;

  const auto vp = node_.declare_parameter("target_planner.viewpoints", std::vector<double>{});  // x, y, yaw_deg ...
  for (size_t i = 0; i + 2 < vp.size(); i += 3) {
    viewpoints_.push_back(Pose2D{vp[i], vp[i + 1], vp[i + 2] * M_PI / 180.0});
  }
  // Bins from the config file (docs 4.1): classes and x, y, yaw_deg (yaw = direction to face when placing).
  const auto bin_classes = node_.declare_parameter("target_planner.bin_classes", std::vector<std::string>{});
  const auto bin_poses = node_.declare_parameter("target_planner.bin_poses", std::vector<double>{});
  for (size_t i = 0; i < bin_classes.size() && 3 * i + 2 < bin_poses.size(); ++i) {
    RecycleBin b;
    b.bin_class = bin_classes[i];
    b.source = RecycleBin::SOURCE_CONFIG;
    b.tag_id = -1;
    b.pose.header.frame_id = robot_.map_frame();
    b.pose.pose.position.x = bin_poses[3 * i];
    b.pose.pose.position.y = bin_poses[3 * i + 1];
    b.pose.pose.orientation = quaternion_from_yaw(bin_poses[3 * i + 2] * M_PI / 180.0);
    bins_.push_back(b);
    bin_valid_.push_back(true);
  }
  // Approximate bin positions without classes: the AprilTags decide the material (docs/mission-flow.md).
  for (size_t i = bins_.size(); 3 * i + 2 < bin_poses.size(); ++i) {
    RecycleBin b;
    b.source = RecycleBin::SOURCE_CONFIG;
    b.tag_id = -1;
    b.pose.header.frame_id = robot_.map_frame();
    b.pose.pose.position.x = bin_poses[3 * i];
    b.pose.pose.position.y = bin_poses[3 * i + 1];
    b.pose.pose.orientation = quaternion_from_yaw(bin_poses[3 * i + 2] * M_PI / 180.0);
    bins_.push_back(b);
    bin_valid_.push_back(true);
  }
  const auto tag_ids = node_.declare_parameter("target_planner.bin_tag_ids", std::vector<int64_t>{-1});
  const auto tag_classes = node_.declare_parameter("target_planner.bin_tag_classes", std::vector<std::string>{""});
  for (size_t i = 0; i < tag_ids.size() && i < tag_classes.size(); ++i) {
    if (tag_ids[i] >= 0 && !tag_classes[i].empty()) {
      tag_classes_[static_cast<int32_t>(tag_ids[i])] = tag_classes[i];
    }
  }
  bin_match_radius_ = node_.declare_parameter("target_planner.bin_match_radius", bin_match_radius_);
  bin_check_distance_ = node_.declare_parameter("target_planner.bin_check_distance", bin_check_distance_);
  bin_check_retry_extra_ =
    node_.declare_parameter("target_planner.bin_check_retry_extra", bin_check_retry_extra_);
  one_per_class_ = node_.declare_parameter("target_planner.one_per_class", one_per_class_);
  route_pick_detour_ = node_.declare_parameter("target_planner.route_pick_detour", route_pick_detour_);
  block_radius_ = node_.declare_parameter("target_planner.block_radius", block_radius_);
  block_detour_ = node_.declare_parameter("target_planner.block_detour", block_detour_);
  drop_x_ = node_.declare_parameter("place.floor_x", drop_x_);
  // Where a lost object may lie (object_lost, docs/coverage-invalidation-design.md 3).
  lost_area_.pick_radius = node_.declare_parameter("target_planner.lost_radius_pick", lost_area_.pick_radius);
  lost_area_.carry_radius = node_.declare_parameter("target_planner.lost_radius_carry", lost_area_.carry_radius);
  lost_area_.carry_drop_x = node_.declare_parameter("target_planner.carry_drop_x", lost_area_.carry_drop_x);
  lost_area_.place_radius = node_.declare_parameter("target_planner.lost_radius_place", lost_area_.place_radius);
  lost_area_.put_down_radius =
    node_.declare_parameter("target_planner.lost_radius_put_down", lost_area_.put_down_radius);
  lost_area_.bin_distance = bin_distance_;
  lost_area_.floor_x = drop_x_;
  const auto home =node_.declare_parameter("target_planner.home_pose", std::vector<double>{0.0});  // x, y, yaw_deg
  if (home.size() >= 3) {
    home_param_ = Pose2D{home[0], home[1], home[2] * M_PI / 180.0};
  }
  RCLCPP_INFO(node_.get_logger(), "target_planner: %zu viewpoints, %zu bins from the config, %zu tag ids",
    viewpoints_.size(), bins_.size(), tag_classes_.size());

}

void TargetPlanner::tick()
{
  if (home_pending_) {
    if (const auto r = robot_.pose()) {  // the robot pose came late (TF not up yet at the start)
      home_ = r;
      home_pending_ = false;
      RCLCPP_INFO(node_.get_logger(), "home pose (%.2f, %.2f, %.0f deg), first pose after the start", r->x, r->y,
        r->yaw * 180.0 / M_PI);
    }
  }
}

std::string TargetPlanner::bin_class_for(const std::string & object_class)
{
  if (object_class == FloorObject::CLASS_CAN) {return RecycleBin::BIN_CAN;}
  if (object_class == FloorObject::CLASS_BOTTLE) {return RecycleBin::BIN_PLASTIC;}
  if (object_class == FloorObject::CLASS_CARTON) {return RecycleBin::BIN_PAPER;}
  return "";
}

// ---- lists ---------------------------------------------------------------------------------------------

std::vector<int32_t> TargetPlanner::check_unseen(const std::vector<std::pair<double, double>> & seen, double stamp)
{
  std::vector<int32_t> removed;
  if (!forget_unseen_ || !frontiers_) {
    return removed;
  }
  const auto on_floor = [](const FloorObject & o) {
      return o.status != FloorObject::STATUS_PICKED && o.status != FloorObject::STATUS_PLACED;
    };
  for (auto it = objects_.begin(); it != objects_.end(); ) {
    const int32_t id = it->first;
    const FloorObject & o = it->second;
    double cx = 0.0;
    double cy = 0.0;
    if (!on_floor(o) || id == active_ || id == held_ || lost_.count(id) ||
      !frontiers_->visible_now(o.pose.pose.position.x, o.pose.pose.position.y, unseen_margin_, unseen_range_, cx, cy))
    {
      ++it;
      continue;
    }
    bool hit = false;
    for (const auto & [x, y] : seen) {
      if (std::hypot(x - o.pose.pose.position.x, y - o.pose.pose.position.y) <= unseen_match_) {
        hit = true;
        break;
      }
    }
    // Another recorded object nearer the camera, close to the line of sight, may hide it: no verdict.
    bool hidden = false;
    const double lx = o.pose.pose.position.x - cx;
    const double ly = o.pose.pose.position.y - cy;
    const double len = std::hypot(lx, ly);
    for (const auto & [oid, other] : objects_) {
      if (oid == id || !on_floor(other) || len < 1e-6) {
        continue;
      }
      const double ox = other.pose.pose.position.x - cx;
      const double oy = other.pose.pose.position.y - cy;
      const double along = (ox * lx + oy * ly) / len;
      if (along > 0.0 && along < len && std::abs(ox * ly - oy * lx) / len < unseen_shadow_) {
        hidden = true;
        break;
      }
    }
    if (hit || hidden) {
      unseen_.erase(id);
      ++it;
      continue;
    }
    auto & [misses, first] = unseen_[id];
    if (misses == 0) {
      first = stamp;
    }
    ++misses;
    if (misses < unseen_misses_ || stamp - first < unseen_time_) {
      ++it;
      continue;
    }
    RCLCPP_WARN(node_.get_logger(), "object %d (%s) at (%.2f, %.2f) not seen in %d views over %.1f s where it must "
      "show up: removed", id, o.object_class.c_str(), o.pose.pose.position.x, o.pose.pose.position.y, misses, stamp - first);
    removed.push_back(id);
    unseen_.erase(id);
    it = objects_.erase(it);
  }
  return removed;
}

std::vector<int32_t> TargetPlanner::remove_unknown_near(double x, double y, double r)
{
  std::vector<int32_t> removed;
  for (auto it = objects_.begin(); it != objects_.end();) {
    const auto & o = it->second;
    if (it->first != active_ && o.object_class == FloorObject::CLASS_UNKNOWN &&
      o.status == FloorObject::STATUS_DETECTED &&
      std::hypot(o.pose.pose.position.x - x, o.pose.pose.position.y - y) <= r)
    {
      RCLCPP_INFO(node_.get_logger(), "object %d (unknown) at (%.2f, %.2f): no object by the VLM, removed", it->first,
        o.pose.pose.position.x, o.pose.pose.position.y);
      removed.push_back(it->first);
      unseen_.erase(it->first);
      it = objects_.erase(it);
    } else {
      ++it;
    }
  }
  return removed;
}

int32_t TargetPlanner::add_sighting(const Sighting & s)
{
  // Nearest existing object that is still on the floor and may be the same one.
  int32_t best = -1;
  double best_d = merge_distance_;
  for (const auto & [id, o] : objects_) {
    if (o.status == FloorObject::STATUS_PICKED || o.status == FloorObject::STATUS_PLACED) {
      continue;
    }
    const bool same_class = o.object_class == s.object_class ||
      o.object_class == FloorObject::CLASS_UNKNOWN || s.object_class == FloorObject::CLASS_UNKNOWN;
    const double d = std::hypot(o.pose.pose.position.x - s.x, o.pose.pose.position.y - s.y);
    if (same_class && d <= best_d) {
      best = id;
      best_d = d;
    }
  }
  bool cross_class = false;
  if (best < 0 && same_spot_ > 0.0) {
    // target_planner.same_spot: another class this close is the same object seen differently (user 2026-12-13
    // 17:1x: a bottle approached was seen once as a carton 2 cm away -> a second record, visited after the pick).
    // The merge below keeps the more confident class.
    double near_d = same_spot_;
    for (const auto & [id, o] : objects_) {
      if (o.status == FloorObject::STATUS_PICKED || o.status == FloorObject::STATUS_PLACED) {
        continue;
      }
      const double d = std::hypot(o.pose.pose.position.x - s.x, o.pose.pose.position.y - s.y);
      if (d <= near_d) {
        best = id;
        near_d = d;
      }
    }
    if (best >= 0) {
      cross_class = true;
      RCLCPP_INFO(node_.get_logger(), "object %d (%s) seen as %s %.2f m away: the same object, class kept", best,
        objects_[best].object_class.c_str(), s.object_class.c_str(), near_d);
    }
  }
  // target_planner.confirm_confidence: a class below this VLM score is recorded "to look at again" (DETECTED: S3
  // looks again from closer before any frontier), not picked from it (user 2026-12-13 18:1x, 0.7)
  const bool decided = known_class(s.object_class) && !s.partial && s.confidence >= confirm_confidence_;
  if (best < 0 && one_per_class_ && decided) {
    // One object of each class in the maze: a second sighting of a class elsewhere is the same object seen
    // wrongly in one of the two places. Keep the more confident position.
    for (auto & [id, o] : objects_) {
      if (o.object_class != s.object_class || o.status == FloorObject::STATUS_PICKED ||
        o.status == FloorObject::STATUS_PLACED)
      {
        continue;
      }
      const double d = std::hypot(o.pose.pose.position.x - s.x, o.pose.pose.position.y - s.y);
      if (s.confidence >= o.confidence || lost_.count(id)) {
        RCLCPP_WARN(node_.get_logger(), "object %d (%s) seen again %.2f m away (conf %.2f >= %.2f): moved", id,
          o.object_class.c_str(), d, s.confidence, o.confidence);
        o.pose.pose.position.x = s.x;
        o.pose.pose.position.y = s.y;
        o.pose.pose.orientation = quaternion_from_yaw(s.yaw);
        o.posture = s.posture;
        o.height = s.height;
        o.confidence = s.confidence;
        // A decided sighting (this branch) confirms it: a lost object (mark_detected left it DETECTED) can be picked
        // at once instead of being looked at again from closer first (S3).
        if (o.status == FloorObject::STATUS_DETECTED) {
          o.status = FloorObject::STATUS_CONFIRMED;
        }
        // "unreachable" belonged to the old place: the new one gets its own try (user 2026-12-13 18:1x: the bottle
        // moved from a bin front to the open floor kept "unreachable" and was never picked)
        if (o.status == FloorObject::STATUS_UNREACHABLE) {
          o.status = FloorObject::STATUS_CONFIRMED;
          RCLCPP_INFO(node_.get_logger(), "object %d (%s): unreachable cleared at its new place", id,
            o.object_class.c_str());
        }
        found_again(id);
      } else {
        RCLCPP_WARN(node_.get_logger(), "object %d (%s) seen again %.2f m away with lower confidence: ignored",
          id, o.object_class.c_str(), d);
      }
      return id;
    }
  }
  if (best < 0) {
    FloorObject o;
    o.id = next_id_++;
    o.object_class = s.object_class;
    o.posture = s.posture;
    o.pose.header.frame_id = robot_.map_frame();
    o.pose.pose.position.x = s.x;
    o.pose.pose.position.y = s.y;
    o.pose.pose.orientation = quaternion_from_yaw(s.yaw);
    o.height = s.height;
    o.confidence = s.confidence;
    o.status = decided ? FloorObject::STATUS_CONFIRMED : FloorObject::STATUS_DETECTED;
    objects_[o.id] = o;
    RCLCPP_INFO(node_.get_logger(), "object %d: %s at (%.2f, %.2f)%s", o.id, o.object_class.c_str(), s.x, s.y,
      decided ? "" : " (class not decided)");
    return o.id;
  }
  auto & o = objects_[best];
  found_again(best);
  o.pose.pose.position.x = s.x;
  o.pose.pose.position.y = s.y;
  // a sighting of another class at the same spot (cross_class) moves the record, never renames it
  if (decided && (o.object_class == FloorObject::CLASS_UNKNOWN || (!cross_class && s.confidence >= o.confidence))) {
    o.object_class = s.object_class;
    o.posture = s.posture;
    o.pose.pose.orientation = quaternion_from_yaw(s.yaw);
    o.height = s.height;
    o.confidence = s.confidence;
  }
  if (decided && o.status == FloorObject::STATUS_DETECTED) {
    o.status = FloorObject::STATUS_CONFIRMED;
  }
  return best;
}

void TargetPlanner::add_bin(const std::string & bin_class, const Pose2D & pose)
{
  for (size_t i = 0; i < bins_.size(); ++i) {
    if (bin_valid_[i] && bins_[i].bin_class == bin_class) {
      if (bins_[i].source == RecycleBin::SOURCE_DETECTED) {
        bins_[i].pose.pose.position.x = pose.x;
        bins_[i].pose.pose.position.y = pose.y;
        bins_[i].pose.pose.orientation = quaternion_from_yaw(pose.yaw);
      }
      return;
    }
  }
  RecycleBin b;
  b.bin_class = bin_class;
  b.source = RecycleBin::SOURCE_DETECTED;
  b.tag_id = -1;
  b.pose.header.frame_id = robot_.map_frame();
  b.pose.pose.position.x = pose.x;
  b.pose.pose.position.y = pose.y;
  b.pose.pose.orientation = quaternion_from_yaw(pose.yaw);
  bins_.push_back(b);
  bin_valid_.push_back(true);
  RCLCPP_INFO(node_.get_logger(), "bin %zu: %s at (%.2f, %.2f) detected", bins_.size() - 1, bin_class.c_str(),
    pose.x, pose.y);
}

bool TargetPlanner::confirm_bin_tag(int32_t tag_id, const Pose2D & tag)
{
  const auto it = tag_classes_.find(tag_id);
  if (it == tag_classes_.end()) {
    RCLCPP_WARN(node_.get_logger(), "bin tag %d has no material (target_planner.bin_tag_ids), ignored", tag_id);
    return false;
  }
  const std::string & cls = it->second;
  // The bin this tag was read on before, else the nearest configured bin without a material.
  int32_t best = -1;
  double best_d = bin_match_radius_;
  for (size_t i = 0; i < bins_.size(); ++i) {
    if (bin_valid_[i] && bins_[i].tag_id == tag_id) {
      best = static_cast<int32_t>(i);
      break;
    }
    const double d = std::hypot(bins_[i].pose.pose.position.x - tag.x, bins_[i].pose.pose.position.y - tag.y);
    if (bin_valid_[i] && (bins_[i].bin_class.empty() || bins_[i].bin_class == cls) && d <= best_d) {
      best = static_cast<int32_t>(i);
      best_d = d;
    }
  }
  if (best < 0) {
    RecycleBin b;
    b.pose.header.frame_id = robot_.map_frame();
    b.pose.pose.orientation = quaternion_from_yaw(tag.yaw);
    b.tag_id = -1;
    bins_.push_back(b);
    bin_valid_.push_back(true);
    best = static_cast<int32_t>(bins_.size() - 1);
  }
  // A material belongs to one bin: an inferred bin that now turns out to be another one gives it back.
  for (size_t i = 0; i < bins_.size(); ++i) {
    if (static_cast<int32_t>(i) != best && bins_[i].bin_class == cls) {
      bins_[i].bin_class.clear();
      bins_[i].tag_id = -1;
    }
  }
  auto & b = bins_[best];
  // the bin-front waypoints as they were planned (from the pose before this tag moves it)
  const double byaw = yaw_of(b.pose.pose.orientation);
  const double bx0 = b.pose.pose.position.x;
  const double by0 = b.pose.pose.position.y;
  const bool fresh = b.tag_id != tag_id;
  b.bin_class = cls;
  b.source = RecycleBin::SOURCE_TAG;
  b.tag_id = tag_id;
  if (bins_on_wall_) {
    // The bin stands flush against its wall, facing it (user 2026-12-13): the tag moves it along the wall only, its
    // distance from the wall (along the configured facing direction) stays.
    const double ux = std::sin(byaw);
    const double uy = -std::cos(byaw);
    const double s = (tag.x - bx0) * ux + (tag.y - by0) * uy;
    b.pose.pose.position.x = bx0 + s * ux;
    b.pose.pose.position.y = by0 + s * uy;
  } else {
    b.pose.pose.position.x = tag.x;  // the configured yaw (direction to face) is kept
    b.pose.pose.position.y = tag.y;
  }
  if (fresh) {
    RCLCPP_INFO(node_.get_logger(), "bin %d: tag %d -> %s at (%.2f, %.2f)", best, tag_id, cls.c_str(), tag.x,
      tag.y);
  }
  // Bins stand up to about one bin width off their configured place (user 2026-12-11). The tag gives where this
  // one really is: its front waypoint (where placing goes) is taken from the tag, at bin_check_distance, facing the
  // configured direction, and the offset is kept for a bin that is only inferred.
  if (fresh) {
    bin_offset_[best] = {b.pose.pose.position.x - bx0, b.pose.pose.position.y - by0};
  }
  tag_waypoint_[best] = Pose2D{b.pose.pose.position.x - bin_check_distance_ * std::cos(byaw),
    b.pose.pose.position.y - bin_check_distance_ * std::sin(byaw), byaw};
  if (fresh) {
    const auto & w = tag_waypoint_[best];
    RCLCPP_INFO(node_.get_logger(), "bin %d: %.2f m off its configured place, placing goes to (%.2f, %.2f, %.0f deg)",
      best, std::hypot(tag.x - bx0, tag.y - by0), w.x, w.y, w.yaw * 180.0 / M_PI);
  }
  infer_last_bin();
  return true;
}

// Three bins, three materials: with two read, the last bin takes the material left (its tag is still checked
// when it is seen).
void TargetPlanner::infer_last_bin()
{
  if (infer_last_bin_) {   // false: every bin is read from its own tag (bin_check_task visits the third bin too)
    infer_from_other_two("inferred from the other two tags");
  }
}

// S18 (user 2026-12-10): read every tag, but when the last bin front cannot be reached, infer it after all.
bool TargetPlanner::infer_missing_bin()
{
  if (!infer_last_bin_) {   // every bin shows its own tag (user 2026-12-12): never by elimination
    return false;
  }
  return infer_from_other_two("inferred from the other two tags (its front could not be reached)") &&
         bins_confirmed();
}

bool TargetPlanner::infer_from_other_two(const char * why)
{
  std::set<std::string> left{RecycleBin::BIN_CAN, RecycleBin::BIN_PLASTIC, RecycleBin::BIN_PAPER};
  int32_t unknown = -1;
  size_t unknown_count = 0;
  for (size_t i = 0; i < bins_.size(); ++i) {
    if (!bin_valid_[i]) {
      continue;
    }
    if (bins_[i].bin_class.empty()) {
      unknown = static_cast<int32_t>(i);
      ++unknown_count;
    } else {
      left.erase(bins_[i].bin_class);
    }
  }
  if (unknown_count == 1 && left.size() == 1) {
    // never seen: move it by the mean offset of the bins read (they tend to shift together)
    if (!bin_offset_.empty() && !bin_offset_.count(unknown)) {
      double dx = 0.0, dy = 0.0;
      for (const auto & [i, o] : bin_offset_) {dx += o.first; dy += o.second;}
      dx /= bin_offset_.size();
      dy /= bin_offset_.size();
      bins_[unknown].pose.pose.position.x += dx;
      bins_[unknown].pose.pose.position.y += dy;
      bin_offset_[unknown] = {dx, dy};
    }
    bins_[unknown].bin_class = *left.begin();
    bins_[unknown].source = RecycleBin::SOURCE_TAG;
    RCLCPP_INFO(node_.get_logger(), "bin %d: %s %s", unknown, bins_[unknown].bin_class.c_str(), why);
    return true;
  }
  return false;
}

void TargetPlanner::update_position(int32_t object_id, double x, double y)
{
  auto it = objects_.find(object_id);
  if (it != objects_.end()) {
    it->second.pose.pose.position.x = x;
    it->second.pose.pose.position.y = y;
    found_again(object_id);
  }
}

void TargetPlanner::update_class(int32_t object_id, const std::string & object_class, uint8_t posture)
{
  auto it = objects_.find(object_id);
  if (it != objects_.end()) {
    it->second.object_class = object_class;
    it->second.posture = posture;
  }
}

void TargetPlanner::update_yaw(int32_t object_id, double yaw, uint8_t posture)
{
  auto it = objects_.find(object_id);
  if (it != objects_.end()) {
    it->second.pose.pose.orientation.x = 0.0;
    it->second.pose.pose.orientation.y = 0.0;
    it->second.pose.pose.orientation.z = std::sin(0.5 * yaw);
    it->second.pose.pose.orientation.w = std::cos(0.5 * yaw);
    it->second.posture = posture;
  }
}

void TargetPlanner::found_again(int32_t object_id)
{
  if (lost_.erase(object_id) && frontiers_) {
    frontiers_->object_found(object_id);
  }
}

std::optional<FloorObject> TargetPlanner::object(int32_t id) const
{
  const auto it = objects_.find(id);
  if (it == objects_.end()) {
    return std::nullopt;
  }
  return it->second;
}

std::optional<RecycleBin> TargetPlanner::bin(int32_t index) const
{
  if (index < 0 || static_cast<size_t>(index) >= bins_.size() || !bin_valid_[index]) {
    return std::nullopt;
  }
  return bins_[index];
}

std::vector<ClearanceObject> TargetPlanner::floor_objects() const
{
  std::vector<ClearanceObject> out;
  for (const auto & [id, o] : objects_) {
    if (lost_.count(id) || id == held_ || o.status == FloorObject::STATUS_PICKED ||
      o.status == FloorObject::STATUS_PLACED)
    {
      continue;
    }
    out.push_back(ClearanceObject{id, o.pose.pose.position.x, o.pose.pose.position.y});
  }
  return out;
}

size_t TargetPlanner::objects_found() const
{
  size_t n = 0;
  for (const auto & [id, o] : objects_) {
    n += lost_.count(id) ? 0 : 1;
  }
  return n;
}

bool TargetPlanner::pickable(const FloorObject & o) const
{
  return o.status == FloorObject::STATUS_CONFIRMED && known_class(o.object_class) && !lost_.count(o.id);
}

int32_t TargetPlanner::unclear_object() const
{
  int32_t best = -1;
  double best_d = std::numeric_limits<double>::max();
  for (const auto & [id, o] : objects_) {
    const bool unclear = !lost_.count(id) && (o.status == FloorObject::STATUS_DETECTED ||
      (o.status == FloorObject::STATUS_CONFIRMED && !known_class(o.object_class)));
    const double d = distance_to_robot(o.pose.pose.position.x, o.pose.pose.position.y);
    if (unclear && d < best_d) {
      best = id;
      best_d = d;
    }
  }
  return best;
}

double TargetPlanner::distance_to_robot(double x, double y) const
{
  const auto p = robot_.pose();
  return p ? std::hypot(x - p->x, y - p->y) : 0.0;
}

// ---- goals ---------------------------------------------------------------------------------------------

double TargetPlanner::variant(uint8_t attempt) const
{
  return variants_[attempt % variants_.size()];
}

std::optional<Pose2D> TargetPlanner::goal_for(const Task & t) const
{
  switch (t.kind) {
    case TaskKind::SearchViewpoint:
    case TaskKind::Home:
      return t.goal;
    case TaskKind::Object: {
        const auto o = object(t.target_id);
        if (!o) {
          return std::nullopt;
        }
        // Face the object from where the robot is now, turned by the attempt's variant around the object,
        // and stand so it lies reach_x ahead of the wheel axle (base_link).
        const double ox = o->pose.pose.position.x;
        const double oy = o->pose.pose.position.y;
        const auto r = robot_.pose();
        double base = r ? std::atan2(oy - r->y, ox - r->x) : 0.0;
        // Lying object (its yaw = long axis from the depth image): stand on the long axis, facing along it, so the
        // jaw closes across the body. Of the two ends, the one nearer the robot's current direction to the object;
        // the attempt variants turn from there (180 deg = the other end).
        if (lying_along_axis_ && o->posture == FloorObject::POSTURE_LYING) {
          const double axis = yaw_of(o->pose.pose.orientation);
          base = std::abs(wrap(axis - base)) <= M_PI / 2 ? axis : wrap(axis + M_PI);
        }
        const bool on_axis = lying_along_axis_ && o->posture == FloorObject::POSTURE_LYING && !lying_variants_.empty();
        double yaw = wrap(base + (on_axis ? lying_variants_[t.attempt % lying_variants_.size()] : variant(t.attempt)));
        // In a corner only a narrow fan of headings fits the footprint: turn to the nearest one on the map (walls,
        // boxes) rather than plan into the wall (p3_hidden). None near: as before, the planner says no (P2).
        // The other recorded floor objects count too (2026-12-07): the map holds walls and boxes only.
        if (approach_free_ && approach_turn_ > 0.0) {
          const auto free = free_of_objects(approach_free_, floor_objects(), t.target_id, approach_fp_);
          if (const auto h = approach_heading(ox, oy, yaw, reach_x_, reach_x_ + approach_lead_, free,
              approach_turn_))
          {
            yaw = wrap(*h);
          }
        }
        return Pose2D{ox - reach_x_ * std::cos(yaw), oy - reach_x_ * std::sin(yaw), yaw};
      }
    case TaskKind::Bin: {
        const auto b = bin(t.target_id);
        if (!b) {
          return std::nullopt;
        }
        // The pose the tag was read from (first attempt), else the bin-front waypoint (bin_check_distance)
        if (const auto w = tag_waypoint_.find(t.target_id); w != tag_waypoint_.end() && t.attempt == 0) {
          return w->second;
        }
        // The bin-front waypoint (the pose the tag is read from, bin_check_distance), not the placing pose: the
        // robot turns there with room, then drives straight in to bin_distance to place and straight back out
        // (planning_master PLACE, 2026-12-11). At the placing pose a turn swept the bin (p3_random seed 7936).
        const double yaw = wrap(yaw_of(b->pose.pose.orientation) + variant(t.attempt));
        const double bx = b->pose.pose.position.x;
        const double by = b->pose.pose.position.y;
        const double d = std::max(bin_distance_, bin_check_distance_);
        return Pose2D{bx - d * std::cos(yaw), by - d * std::sin(yaw), yaw};
      }
    default:
      return std::nullopt;
  }
}

std::vector<Pose2D> TargetPlanner::goal_candidates(const Task & t) const
{
  std::vector<Pose2D> out;
  const auto main = goal_for(t);
  if (!main) {
    return out;
  }
  const auto o = t.kind == TaskKind::Object ? object(t.target_id) : std::nullopt;
  if (!o || !lying_along_axis_ || o->posture != FloorObject::POSTURE_LYING || lying_axis_offsets_.size() < 2) {
    out.push_back(*main);
    return out;
  }
  // Around the long-axis heading of this attempt (goal_for without the corner turn), each offset: stand reach_x
  // before the object facing it.
  const double ox = o->pose.pose.position.x;
  const double oy = o->pose.pose.position.y;
  const auto r = robot_.pose();
  const double to_obj = r ? std::atan2(oy - r->y, ox - r->x) : 0.0;
  const double axis = yaw_of(o->pose.pose.orientation);
  const double end = std::abs(wrap(axis - to_obj)) <= M_PI / 2 ? axis : wrap(axis + M_PI);
  const double base = wrap(end + (lying_variants_.empty() ? variant(t.attempt) :
    lying_variants_[t.attempt % lying_variants_.size()]));
  for (const double d : lying_axis_offsets_) {
    const double yaw = wrap(base + d);
    out.push_back(Pose2D{ox - reach_x_ * std::cos(yaw), oy - reach_x_ * std::sin(yaw), yaw});
  }
  return out;
}

// ---- MissionQueries ------------------------------------------------------------------------------------

bool TargetPlanner::has_pickable_object() const
{
  for (const auto & [id, o] : objects_) {
    if (pickable(o)) {
      return true;
    }
  }
  return false;
}

Task TargetPlanner::next_object_task() const
{
  // Nearest in a straight line (docs 4.1 asks for path length; a straight line is enough in the maze for now).
  int32_t best = -1;
  double best_d = std::numeric_limits<double>::max();
  for (const auto & [id, o] : objects_) {
    const double d = distance_to_robot(o.pose.pose.position.x, o.pose.pose.position.y);
    if (pickable(o) && d < best_d) {
      best = id;
      best_d = d;
    }
  }
  return object_task(best);
}

Task TargetPlanner::object_task(int32_t object_id) const
{
  Task t;
  t.kind = TaskKind::Object;
  t.target_id = object_id;
  if (const auto g = goal_for(t)) {
    t.goal = *g;
  }
  return t;
}

int32_t TargetPlanner::bin_index_for(const std::string & object_class) const
{
  const auto wanted = bin_class_for(object_class);
  for (size_t i = 0; i < bins_.size(); ++i) {
    if (bin_valid_[i] && !wanted.empty() && bins_[i].bin_class == wanted) {
      return static_cast<int32_t>(i);
    }
  }
  return -1;
}

bool TargetPlanner::knows_bin_for_held_object() const
{
  const auto o = object(held_);
  return o && bin_index_for(o->object_class) >= 0;
}

Task TargetPlanner::bin_task() const
{
  Task t;
  t.kind = TaskKind::Bin;
  const auto o = object(held_);
  t.target_id = o ? bin_index_for(o->object_class) : -1;
  if (const auto g = goal_for(t)) {
    t.goal = *g;
  }
  return t;
}

double TargetPlanner::bin_drive_in(const Pose2D & robot, int32_t bin_index) const
{
  const auto b = bin(bin_index);
  if (!b) {
    return 0.0;
  }
  const double ahead = std::cos(robot.yaw) * (b->pose.pose.position.x - robot.x) +
    std::sin(robot.yaw) * (b->pose.pose.position.y - robot.y);
  return ahead - bin_distance_;
}

bool TargetPlanner::bin_from_config(int32_t bin_index) const
{
  const auto b = bin(bin_index);
  return b && b->source == RecycleBin::SOURCE_CONFIG;
}

bool TargetPlanner::viewpoints_left(size_t index) const {return index < viewpoints_.size();}

Task TargetPlanner::viewpoint_task(size_t index) const
{
  Task t;
  t.kind = TaskKind::SearchViewpoint;
  t.target_id = static_cast<int32_t>(index);
  if (index < viewpoints_.size()) {
    t.goal = viewpoints_[index];
  }
  return t;
}

bool TargetPlanner::gripper_holds_object() const {return robot_.gripper_holds();}

void TargetPlanner::mark_unreachable(int32_t object_id, const std::string & why)
{
  auto it = objects_.find(object_id);
  if (it != objects_.end()) {
    it->second.status = FloorObject::STATUS_UNREACHABLE;
    RCLCPP_WARN(node_.get_logger(), "object %d (%s) unreachable: %s", object_id, it->second.object_class.c_str(),
      why.c_str());
  }
}

void TargetPlanner::mark_detected(int32_t object_id)
{
  auto it = objects_.find(object_id);
  if (it != objects_.end()) {
    it->second.status = FloorObject::STATUS_DETECTED;
    lost_.insert(object_id);
  }
  if (held_ == object_id) {
    held_ = -1;
  }
}

void TargetPlanner::object_lost(int32_t object_id, LostCause cause)
{
  std::optional<std::pair<double, double>> recorded;
  if (const auto o = object(object_id)) {
    recorded = std::make_pair(o->pose.pose.position.x, o->pose.pose.position.y);
  }
  const auto area = lost_area(cause, robot_.pose(), recorded, lost_area_);
  if (!area) {
    RCLCPP_WARN(node_.get_logger(), "object %d %s: no robot pose or record, coverage kept", object_id,
      lost_cause_name(cause));
    return;
  }
  RCLCPP_INFO(node_.get_logger(), "object %d %s: look again within %.2f m of (%.2f, %.2f)", object_id,
    lost_cause_name(cause), area->radius, area->x, area->y);
  if (frontiers_) {
    frontiers_->forget_seen(area->x, area->y, area->radius, object_id);
  }
}

void TargetPlanner::mark_picked(int32_t object_id)
{
  auto it = objects_.find(object_id);
  if (it != objects_.end()) {
    it->second.status = FloorObject::STATUS_PICKED;
  }
  held_ = object_id;
  // Not an obstacle any more: tell the costmap now, not at the next timer tick (up to 0.5 s). The next plan starts
  // right here (a failed retreat, K10, plans 0.1 s later), and the old spot sits under the turning footprint.
}

void TargetPlanner::mark_placed(int32_t object_id)
{
  auto it = objects_.find(object_id);
  if (it != objects_.end()) {
    it->second.status = FloorObject::STATUS_PLACED;
  }
  if (held_ == object_id) {
    held_ = -1;
  }
}

std::vector<FloorObject> TargetPlanner::all_objects() const
{
  std::vector<FloorObject> out;
  out.reserve(objects_.size());
  for (const auto & [id, o] : objects_) {
    out.push_back(o);
  }
  return out;
}

std::vector<bool> TargetPlanner::bins_checked() const
{
  std::vector<bool> out(bins_.size(), false);
  for (const auto i : checked_bins_) {
    if (i >= 0 && static_cast<size_t>(i) < out.size()) {
      out[i] = true;
    }
  }
  return out;
}

void TargetPlanner::forget_bin(int32_t bin_index)
{
  if (bin_index >= 0 && static_cast<size_t>(bin_index) < bins_.size()) {
    bin_valid_[bin_index] = false;
    tag_waypoint_.erase(bin_index);
  }
}

// F30 policy (b) (2026-12-07): the bin fronts once more, bin_check_retry_extra farther (more of the bin in view).
void TargetPlanner::retry_bin_checks()
{
  checked_bins_.clear();
  bin_check_retry_ = true;
}

// L10: the material of this bin came from its tag: forget it, so the tag is read again from its front.
bool TargetPlanner::recheck_bin(int32_t bin_index)
{
  if (bin_index < 0 || static_cast<size_t>(bin_index) >= bins_.size() || !bin_valid_[bin_index] ||
    bins_[bin_index].tag_id < 0)
  {
    return false;
  }
  RCLCPP_WARN(node_.get_logger(), "bin %d (%s, tag %d) not confirmed at the place check: read its tag again",
    bin_index, bins_[bin_index].bin_class.c_str(), bins_[bin_index].tag_id);
  bins_[bin_index].bin_class.clear();
  bins_[bin_index].tag_id = -1;
  checked_bins_.erase(bin_index);
  bin_check_retry_ = true;
  return true;
}

// ---- mission flow (docs/mission-flow.md) ------------------------------------------------------------------

bool TargetPlanner::bin_material_known(int32_t bin_index) const
{
  const auto i = static_cast<size_t>(bin_index);
  return bin_index >= 0 && i < bins_.size() && bin_valid_[i] && !bins_[i].bin_class.empty();
}

bool TargetPlanner::bins_confirmed() const
{
  for (const auto & material : {RecycleBin::BIN_CAN, RecycleBin::BIN_PLASTIC, RecycleBin::BIN_PAPER}) {
    bool found = false;
    for (size_t i = 0; i < bins_.size() && !found; ++i) {
      found = bin_valid_[i] && bins_[i].bin_class == material;
    }
    if (!found) {
      return false;
    }
  }
  return true;
}

// Front of the nearest bin without a material: bins not checked yet first, then (second round) the checked ones.
Task TargetPlanner::bin_check_task() const
{
  Task t;
  t.kind = TaskKind::SearchViewpoint;
  const auto r = robot_.pose();
  for (int round = 0; round < 2 && t.target_id < 0; ++round) {
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < bins_.size(); ++i) {
      const int32_t id = static_cast<int32_t>(i);
      if (!bin_valid_[i] || !bins_[i].bin_class.empty() || (round == 0 && checked_bins_.count(id)) ||
        (!bin_read_.empty() && !bin_read_.count(id)))
      {
        continue;
      }
      // look k at this bin: bin_view_angles[k % n] off its facing direction, (k / n) bin_view_step farther
      const auto looks = bin_looks_.find(id);
      int k = looks == bin_looks_.end() ? 0 : looks->second;
      const auto side = side_stops_.find(id);
      // A bin with a side stop: even looks from the side stop, odd looks from the usual front spots (the lane may be
      // blocked by an object, 2026-12-13); the arm turns to the bin from either (aim_arm_at_bins).
      const bool use_side = side != side_stops_.end() && k % 2 == 0;
      if (side != side_stops_.end()) {
        k /= 2;
      }
      const int n = static_cast<int>(bin_view_angles_.size());
      const double yaw = yaw_of(bins_[i].pose.pose.orientation) + bin_view_angles_[k % n] * M_PI / 180.0;
      const double dist = bin_check_distance_ + (bin_check_retry_ ? bin_check_retry_extra_ : 0.0) + (k / n) * bin_view_step_;
      const Pose2D g{bins_[i].pose.pose.position.x - dist * std::cos(yaw),
        bins_[i].pose.pose.position.y - dist * std::sin(yaw), yaw};
      Pose2D goal = use_side ? side->second : g;
      // bin_keep_heading_deg (with aim_arm_at_bins): joint1 turns to the bin, so the stop keeps the heading the robot
      // arrives with, turned only as far as brings the bin within this of it (user 2026-12-13: no body turn for tags)
      if (aim_arm_at_bins_ && bin_keep_heading_ > 0.0 && r && std::hypot(goal.x - r->x, goal.y - r->y) > 0.05) {
        const double way = std::atan2(goal.y - r->y, goal.x - r->x);
        const double to_bin = std::atan2(bins_[i].pose.pose.position.y - goal.y, bins_[i].pose.pose.position.x - goal.x);
        goal.yaw = to_bin - std::clamp(std::remainder(to_bin - way, 2.0 * M_PI), -bin_keep_heading_, bin_keep_heading_);
      }
      const double d = r ? std::hypot(goal.x - r->x, goal.y - r->y) : static_cast<double>(i);
      if (d < best) {
        best = d;
        t.target_id = kBinCheck + id;
        t.goal = goal;
      }
    }
  }
  return t;
}

std::optional<double> TargetPlanner::bin_look_joint1(int32_t bin_index, const Pose2D & r) const
{
  const auto i = static_cast<size_t>(bin_index);
  if (!aim_arm_at_bins_ && !side_stops_.count(bin_index)) {
    return std::nullopt;
  }
  if (bin_index < 0 || i >= bins_.size()) {
    return std::nullopt;
  }
  const auto & b = bins_[i].pose.pose.position;
  // from the joint1 axis (arm_ik J1_X: 0.08 m behind base_link), within control's joint1 limit (arm_ik LIMITS +-1.52;
  // 1.6 was refused, F90, 2026-12-13)
  const double ax = r.x + arm_axis_x_ * std::cos(r.yaw);
  const double ay = r.y + arm_axis_x_ * std::sin(r.yaw);
  const double a = std::remainder(std::atan2(b.y - ay, b.x - ax) - r.yaw, 2.0 * M_PI);
  return std::clamp(a, -joint1_max_, joint1_max_);
}

void TargetPlanner::set_bin_centre(int32_t i, double x, double y)
{
  if (i < 0 || static_cast<size_t>(i) >= bins_.size()) {
    return;
  }
  auto & b = bins_[i];
  const double dx = x - b.pose.pose.position.x;
  const double dy = y - b.pose.pose.position.y;
  b.pose.pose.position.x = x;
  b.pose.pose.position.y = y;
  const auto w = tag_waypoint_.find(i);
  if (w != tag_waypoint_.end()) {
    w->second.x += dx;
    w->second.y += dy;
  }
}

bool TargetPlanner::near_side_stop(const Pose2D & p, double radius) const
{
  // In the lane only: behind the stop along its heading (up to `radius`), within 0.10 m of the lane line, facing
  // along it (30 deg). A look at the same bin from its front spot is not in the lane: it turns as anywhere else
  // (2026-12-13: it backed up 0.70 m there).
  for (const auto & [bin, s] : side_stops_) {
    (void)bin;
    const double dx = p.x - s.x;
    const double dy = p.y - s.y;
    const double along = dx * std::cos(s.yaw) + dy * std::sin(s.yaw);     // <= 0: behind the stop
    const double across = -dx * std::sin(s.yaw) + dy * std::cos(s.yaw);
    if (along <= 0.05 && along >= -radius && std::abs(across) < 0.10 &&
      std::abs(std::remainder(p.yaw - s.yaw, 2.0 * M_PI)) < 30.0 * M_PI / 180.0)
    {
      return true;
    }
  }
  return false;
}

bool TargetPlanner::all_objects_found() const
{
  for (const auto & cls : {FloorObject::CLASS_CAN, FloorObject::CLASS_BOTTLE, FloorObject::CLASS_CARTON}) {
    bool found = false;
    for (const auto & [id, o] : objects_) {
      found = found || o.object_class == cls;
    }
    if (!found) {
      return false;
    }
  }
  return true;
}

// On the way to the bins: detour = |robot-object| + |object-B| - |robot-B|, B = the last viewpoint (it looks at
// the bins), else the middle of the configured bins. Straight lines, like next_object_task().
Task TargetPlanner::on_route_object_task() const
{
  Task none;
  none.kind = TaskKind::Object;
  const auto r = robot_.pose();
  std::optional<std::pair<double, double>> b;
  if (!viewpoints_.empty()) {
    b = std::make_pair(viewpoints_.back().x, viewpoints_.back().y);
  } else {
    double x = 0.0, y = 0.0;
    size_t n = 0;
    for (size_t i = 0; i < bins_.size(); ++i) {
      if (bin_valid_[i]) {
        x += bins_[i].pose.pose.position.x;
        y += bins_[i].pose.pose.position.y;
        ++n;
      }
    }
    if (n > 0) {
      b = std::make_pair(x / n, y / n);
    }
  }
  if (!r || !b) {
    return none;
  }
  const double direct = std::hypot(b->first - r->x, b->second - r->y);
  int32_t best = -1;
  double best_detour = route_pick_detour_;
  for (const auto & [id, o] : objects_) {
    if (!pickable(o)) {
      continue;
    }
    const double ox = o.pose.pose.position.x;
    const double oy = o.pose.pose.position.y;
    const double detour = std::hypot(ox - r->x, oy - r->y) + std::hypot(b->first - ox, b->second - oy) - direct;
    if (detour <= best_detour) {
      best = id;
      best_detour = detour;
    }
  }
  if (best >= 0) {
    RCLCPP_INFO(node_.get_logger(), "object %d is on the way to the bins (detour %.2f m)", best, best_detour);
    return object_task(best);
  }
  return none;
}

// The recorded object that blocks the way to t's goal. Best: the first object (within block_radius, half the
// robot width plus the object) on the way the SLAM map allows without floor objects (coverage map). Without a
// map: the smallest straight-line detour on the way to the goal (block_detour), then the rest of the last path.
// The target object itself and the held object do not count.
int32_t TargetPlanner::blocking_object(const Task & t, bool include_unpickable) const
{
  const auto counts = [this, include_unpickable](const FloorObject & o) {
      return pickable(o) || (include_unpickable && o.status == FloorObject::STATUS_UNREACHABLE && !lost_.count(o.id));
    };
  const auto r = robot_.pose();
  if (!r) {
    return -1;
  }
  const auto goal = goal_for(t);
  // Best: the way to the goal on the map without floor objects; the first object on it (from the robot) blocks.
  if (goal && frontiers_) {
    const auto way = frontiers_->path_without_objects(*r, *goal);
    for (const auto & [px, py] : way) {
      for (const auto & [id, o] : objects_) {
        if (!counts(o) || id == held_ || (t.kind == TaskKind::Object && id == t.target_id)) {
          continue;
        }
        if (std::hypot(o.pose.pose.position.x - px, o.pose.pose.position.y - py) <= block_radius_) {
          return id;
        }
      }
    }
    if (!way.empty()) {
      return -1;  // the way exists without objects and none lies on it: walls or the footprint, not an object
    }
  }
  if (goal) {
    const double direct = std::hypot(goal->x - r->x, goal->y - r->y);
    int32_t best = -1;
    double best_detour = block_detour_;
    for (const auto & [id, o] : objects_) {
      if (!counts(o) || id == held_ || (t.kind == TaskKind::Object && id == t.target_id)) {
        continue;
      }
      const double ox = o.pose.pose.position.x;
      const double oy = o.pose.pose.position.y;
      const double detour = std::hypot(ox - r->x, oy - r->y) + std::hypot(goal->x - ox, goal->y - oy) - direct;
      if (detour <= best_detour) {
        best = id;
        best_detour = detour;
      }
    }
    if (best >= 0) {
      return best;
    }
  }
  const auto & poses = last_path_.poses;
  if (poses.empty()) {
    return -1;
  }
  size_t from = 0;
  double near = std::numeric_limits<double>::max();
  for (size_t i = 0; i < poses.size(); ++i) {
    const double d = std::hypot(poses[i].pose.position.x - r->x, poses[i].pose.position.y - r->y);
    if (d < near) {
      near = d;
      from = i;
    }
  }
  int32_t best = -1;
  double best_d = block_radius_;
  for (const auto & [id, o] : objects_) {
    if (!counts(o) || id == held_ || (t.kind == TaskKind::Object && id == t.target_id)) {
      continue;
    }
    for (size_t i = from; i < poses.size(); ++i) {
      const double d = std::hypot(poses[i].pose.position.x - o.pose.pose.position.x,
        poses[i].pose.position.y - o.pose.pose.position.y);
      if (d <= best_d) {
        best = id;
        best_d = d;
      }
    }
  }
  return best;
}

void TargetPlanner::mark_dropped(int32_t object_id)
{
  auto it = objects_.find(object_id);
  const auto r = robot_.pose();
  if (it != objects_.end()) {
    it->second.status = FloorObject::STATUS_CONFIRMED;
    lost_.erase(object_id);
    if (r) {
      it->second.pose.pose.position.x = r->x + drop_x_ * std::cos(r->yaw);
      it->second.pose.pose.position.y = r->y + drop_x_ * std::sin(r->yaw);
    } else {
      lost_.insert(object_id);  // position unknown: wait for a sighting
    }
    RCLCPP_INFO(node_.get_logger(), "object %d (%s) put down on the floor", object_id,
      it->second.object_class.c_str());
  }
  if (held_ == object_id) {
    held_ = -1;
  }
}

bool TargetPlanner::frontier_left() const
{
  const auto r = robot_.pose();
  return frontiers_ && r && frontiers_->next_frontier(*r).has_value();
}

Task TargetPlanner::frontier_task() const
{
  Task t;
  t.kind = TaskKind::SearchViewpoint;
  t.target_id = -1;
  const auto r = robot_.pose();
  if (frontiers_ && r) {
    if (const auto g = frontiers_->next_frontier(*r)) {
      t.goal = *g;
    }
  }
  return t;
}

void TargetPlanner::skip_frontier(const Task & t, FrontierSkip why)
{
  if (frontiers_) {
    frontiers_->skip(t.goal, why);
  }
}

void TargetPlanner::remember_home()
{
  home_ = home_param_ ? home_param_ : robot_.pose();
  home_pending_ = false;
  if (home_) {
    RCLCPP_INFO(node_.get_logger(), "home pose (%.2f, %.2f, %.0f deg)", home_->x, home_->y,
      home_->yaw * 180.0 / M_PI);
  } else {
    // Under load the TF can come a little after /hw/start: take the first pose then (the robot has hardly moved;
    // without it the mission ends where it finishes, K5 instead of K12).
    home_pending_ = true;
    RCLCPP_WARN(node_.get_logger(), "no robot pose at the start yet: the first pose to come is the start");
  }
}

Task TargetPlanner::home_task() const
{
  Task t;
  t.kind = TaskKind::Home;
  if (home_) {
    t.goal = *home_;
  }
  return t;
}

// ---- obstacles (docs 4.1) --------------------------------------------------------------------------------

// Camera layer of the planning grid (plan 5-2): every recorded floor object still lying where it was seen, except the
// one being approached (the approach pose stands inside its padding) and the held one.
std::vector<std::pair<double, double>> TargetPlanner::obstacle_objects() const
{
  std::vector<std::pair<double, double>> out;
  for (const auto & [id, o] : objects_) {
    if (id == active_ || id == held_ || (lost_.count(id) && !lost_objects_block_) ||
      o.status == FloorObject::STATUS_PICKED ||
      o.status == FloorObject::STATUS_PLACED)
    {
      continue;
    }
    if (!unknown_objects_block_ && o.object_class == FloorObject::CLASS_UNKNOWN) {
      continue;   // LiDAR still sees anything tall; the walls and boxes are in the map
    }
    out.emplace_back(o.pose.pose.position.x, o.pose.pose.position.y);
  }
  return out;
}

}  // namespace logicat_mission
