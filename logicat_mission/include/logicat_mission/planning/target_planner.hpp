// target_planner: object / bin / viewpoint lists, next target choice, approach pose.
// docs/state-machine-design.md 4.1. Answers the mission state machine's guard questions.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "logicat_interfaces/msg/floor_object.hpp"
#include "logicat_interfaces/msg/recycle_bin.hpp"
#include "logicat_mission/state/mission_state_machine.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

class TargetPlanner : public MissionQueries
{
public:
  explicit TargetPlanner(rclcpp::Node & node);

  // Merge new detections (same class within merge_distance = same object). TODO
  void update_objects(const std::vector<logicat_interfaces::msg::FloorObject> & objects);
  void update_bins(const std::vector<logicat_interfaces::msg::RecycleBin> & bins);
  // Stand so the object lies pick.reach_x ahead of the axle; attempt picks the direction variant. TODO
  Pose2D approach_pose(int32_t object_id, uint8_t attempt) const;

  // MissionQueries
  bool has_pickable_object() const override;
  Task next_object_task() const override;
  Task object_task(int32_t object_id) const override;
  bool knows_bin_for_held_object() const override;
  Task bin_task() const override;
  bool bin_from_config(int32_t bin_index) const override;
  bool viewpoints_left(size_t index) const override;
  Task viewpoint_task(size_t index) const override;
  bool gripper_holds_object() const override;
  void mark_unreachable(int32_t object_id, const std::string & why) override;
  void mark_detected(int32_t object_id) override;
  void mark_picked(int32_t object_id) override;
  void mark_placed(int32_t object_id) override;
  void forget_bin(int32_t bin_index) override;

private:
  rclcpp::Node & node_;
  std::map<int32_t, logicat_interfaces::msg::FloorObject> objects_;
  std::vector<logicat_interfaces::msg::RecycleBin> bins_;
  std::vector<Pose2D> viewpoints_;
  double reach_x_{0.16};
  double merge_distance_{0.05};
  std::string obstacles_topic_{"/floor_objects/obstacles"};  // PointCloud2 for the Nav2 obstacle layers (docs 4.1, 4.7)
};

}  // namespace logicat_mission
