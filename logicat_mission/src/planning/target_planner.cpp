#include "logicat_mission/planning/target_planner.hpp"

namespace logicat_mission
{

TargetPlanner::TargetPlanner(rclcpp::Node & node)
: node_(node)
{
  reach_x_ = node_.declare_parameter("target_planner.reach_x", 0.16);
  merge_distance_ = node_.declare_parameter("target_planner.merge_distance", 0.05);
  obstacles_topic_ = node_.declare_parameter("target_planner.obstacles_topic", obstacles_topic_);
  const auto vp = node_.declare_parameter("target_planner.viewpoints", std::vector<double>{});  // x, y, yaw_deg ...
  for (size_t i = 0; i + 2 < vp.size(); i += 3) {
    viewpoints_.push_back(Pose2D{vp[i], vp[i + 1], vp[i + 2] * M_PI / 180.0});
  }
}

void TargetPlanner::update_objects(const std::vector<logicat_interfaces::msg::FloorObject> &) {}  // TODO
void TargetPlanner::update_bins(const std::vector<logicat_interfaces::msg::RecycleBin> &) {}  // TODO
Pose2D TargetPlanner::approach_pose(int32_t, uint8_t) const {return Pose2D();}  // TODO

bool TargetPlanner::has_pickable_object() const {return false;}  // TODO
Task TargetPlanner::next_object_task() const {return Task();}  // TODO
Task TargetPlanner::object_task(int32_t) const {return Task();}  // TODO: Object task with approach_pose
bool TargetPlanner::knows_bin_for_held_object() const {return false;}  // TODO
Task TargetPlanner::bin_task() const {return Task();}  // TODO
bool TargetPlanner::bin_from_config(int32_t) const {return false;}  // TODO
bool TargetPlanner::viewpoints_left(size_t index) const {return index < viewpoints_.size();}

Task TargetPlanner::viewpoint_task(size_t index) const
{
  Task t;
  t.kind = TaskKind::SearchViewpoint;
  if (index < viewpoints_.size()) {
    t.goal = viewpoints_[index];
  }
  return t;
}

bool TargetPlanner::gripper_holds_object() const {return false;}  // TODO: gripper position > closed + margin
void TargetPlanner::mark_unreachable(int32_t, const std::string &) {}  // TODO
void TargetPlanner::mark_detected(int32_t) {}  // TODO
void TargetPlanner::mark_picked(int32_t) {}  // TODO
void TargetPlanner::mark_placed(int32_t) {}  // TODO
void TargetPlanner::forget_bin(int32_t) {}  // TODO

}  // namespace logicat_mission
