#include "logicat_mission/planning/target_planner.hpp"

#include <cmath>
#include <limits>

#include "sensor_msgs/point_cloud2_iterator.hpp"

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
  bin_distance_ = node_.declare_parameter("target_planner.bin_distance", bin_distance_);
  merge_distance_ = node_.declare_parameter("target_planner.merge_distance", merge_distance_);
  obstacle_radius_ = node_.declare_parameter("target_planner.obstacle_radius", obstacle_radius_);
  const auto obstacles_topic =
    node_.declare_parameter("target_planner.obstacles_topic", std::string("/floor_objects/obstacles"));
  const auto deg = node_.declare_parameter(
    "target_planner.approach_variants_deg", std::vector<double>{0.0, 30.0, -30.0, 60.0, -60.0});
  for (double d : deg) {
    variants_.push_back(d * M_PI / 180.0);
  }
  if (variants_.empty()) {
    variants_.push_back(0.0);
  }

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
    b.pose.header.frame_id = robot_.map_frame();
    b.pose.pose.position.x = bin_poses[3 * i];
    b.pose.pose.position.y = bin_poses[3 * i + 1];
    b.pose.pose.orientation = quaternion_from_yaw(bin_poses[3 * i + 2] * M_PI / 180.0);
    bins_.push_back(b);
    bin_valid_.push_back(true);
  }
  RCLCPP_INFO(node_.get_logger(), "target_planner: %zu viewpoints, %zu bins from the config",
    viewpoints_.size(), bins_.size());

  obstacles_pub_ = node_.create_publisher<sensor_msgs::msg::PointCloud2>(obstacles_topic, 1);
  obstacles_timer_ = node_.create_wall_timer(std::chrono::milliseconds(500), [this]() {publish_obstacles();});
}

std::string TargetPlanner::bin_class_for(const std::string & object_class)
{
  if (object_class == FloorObject::CLASS_CAN) {return RecycleBin::BIN_CAN;}
  if (object_class == FloorObject::CLASS_BOTTLE) {return RecycleBin::BIN_PLASTIC;}
  if (object_class == FloorObject::CLASS_CARTON) {return RecycleBin::BIN_PAPER;}
  return "";
}

// ---- lists ---------------------------------------------------------------------------------------------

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
  const bool decided = known_class(s.object_class) && !s.partial;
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
  lost_.erase(best);
  o.pose.pose.position.x = s.x;
  o.pose.pose.position.y = s.y;
  if (decided && (o.object_class == FloorObject::CLASS_UNKNOWN || s.confidence >= o.confidence)) {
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
  b.pose.header.frame_id = robot_.map_frame();
  b.pose.pose.position.x = pose.x;
  b.pose.pose.position.y = pose.y;
  b.pose.pose.orientation = quaternion_from_yaw(pose.yaw);
  bins_.push_back(b);
  bin_valid_.push_back(true);
  RCLCPP_INFO(node_.get_logger(), "bin %zu: %s at (%.2f, %.2f) detected", bins_.size() - 1, bin_class.c_str(),
    pose.x, pose.y);
}

void TargetPlanner::update_position(int32_t object_id, double x, double y)
{
  auto it = objects_.find(object_id);
  if (it != objects_.end()) {
    it->second.pose.pose.position.x = x;
    it->second.pose.pose.position.y = y;
    lost_.erase(object_id);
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
        const double base = r ? std::atan2(oy - r->y, ox - r->x) : 0.0;
        const double yaw = wrap(base + variant(t.attempt));
        return Pose2D{ox - reach_x_ * std::cos(yaw), oy - reach_x_ * std::sin(yaw), yaw};
      }
    case TaskKind::Bin: {
        const auto b = bin(t.target_id);
        if (!b) {
          return std::nullopt;
        }
        const double yaw = wrap(yaw_of(b->pose.pose.orientation) + variant(t.attempt));
        const double bx = b->pose.pose.position.x;
        const double by = b->pose.pose.position.y;
        return Pose2D{bx - bin_distance_ * std::cos(yaw), by - bin_distance_ * std::sin(yaw), yaw};
      }
    default:
      return std::nullopt;
  }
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

void TargetPlanner::mark_picked(int32_t object_id)
{
  auto it = objects_.find(object_id);
  if (it != objects_.end()) {
    it->second.status = FloorObject::STATUS_PICKED;
  }
  held_ = object_id;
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

void TargetPlanner::forget_bin(int32_t bin_index)
{
  if (bin_index >= 0 && static_cast<size_t>(bin_index) < bins_.size()) {
    bin_valid_[bin_index] = false;
  }
}

// ---- obstacles (docs 4.1) --------------------------------------------------------------------------------

void TargetPlanner::publish_obstacles()
{
  std::vector<std::pair<double, double>> centres;
  for (const auto & [id, o] : objects_) {
    if (id == active_ || lost_.count(id) || o.status == FloorObject::STATUS_PICKED ||
      o.status == FloorObject::STATUS_PLACED)
    {
      continue;
    }
    centres.emplace_back(o.pose.pose.position.x, o.pose.pose.position.y);
  }
  constexpr int kRing = 8;
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = node_.now();
  cloud.header.frame_id = robot_.map_frame();
  sensor_msgs::PointCloud2Modifier mod(cloud);
  mod.setPointCloud2FieldsByString(1, "xyz");
  mod.resize(centres.size() * (kRing + 1));
  sensor_msgs::PointCloud2Iterator<float> x(cloud, "x"), y(cloud, "y"), z(cloud, "z");
  for (const auto & [cx, cy] : centres) {
    for (int k = 0; k <= kRing; ++k, ++x, ++y, ++z) {
      const double r = k == kRing ? 0.0 : obstacle_radius_;
      const double a = 2.0 * M_PI * k / kRing;
      *x = static_cast<float>(cx + r * std::cos(a));
      *y = static_cast<float>(cy + r * std::sin(a));
      *z = 0.05f;
    }
  }
  obstacles_pub_->publish(cloud);
}

}  // namespace logicat_mission
