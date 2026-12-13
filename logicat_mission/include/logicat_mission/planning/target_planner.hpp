// target_planner: object / bin / viewpoint lists, next target choice, approach pose.
// docs/state-machine-design.md 4.1. Answers the mission state machine's guard questions (MissionQueries).
#pragma once

#include <algorithm>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "logicat_interfaces/msg/floor_object.hpp"
#include "logicat_interfaces/msg/recycle_bin.hpp"
#include "logicat_mission/planning/lost_area.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/planning/turn_clearance.hpp"
#include "logicat_mission/state/mission_state_machine.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

using FloorObject = logicat_interfaces::msg::FloorObject;
using RecycleBin = logicat_interfaces::msg::RecycleBin;

// One object seen in one scan step, already in the map frame (search fills it).
struct Sighting
{
  std::string object_class;   // FloorObject.CLASS_*
  uint8_t posture{FloorObject::POSTURE_UNKNOWN};
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
  double height{0.0};
  double confidence{0.0};
  bool partial{false};
};

// Frontier goals for the explore phase (coverage map of what the camera has seen, docs/mission-flow.md).
class FrontierSource
{
public:
  virtual ~FrontierSource() = default;
  // Pose to scan from next (nearest frontier), or nothing when no frontier is left.
  virtual std::optional<Pose2D> next_frontier(const Pose2D & robot) const = 0;
  // Do not offer frontiers near this goal again: it could not be reached (P4) or it was visited (K4).
  virtual void skip(const Pose2D & goal, FrontierSkip why) = 0;
  // Path on the SLAM map (walls and boxes only, floor objects ignored) from `from` to `to`, empty if none:
  // the objects lying on it are the ones that block the way (P9, X1).
  virtual std::vector<std::pair<double, double>> path_without_objects(const Pose2D &, const Pose2D &) const
  {
    return {};
  }
  // A lost object may lie within this circle (map frame): its floor counts as not seen again (object_lost).
  virtual void forget_seen(double /*x*/, double /*y*/, double /*radius*/, int32_t /*object_id*/) {}
  // The object is recorded again: the floor forgotten for it needs no extra look.
  virtual void object_found(int32_t /*object_id*/) {}
};

class TargetPlanner : public MissionQueries
{
public:
  TargetPlanner(rclcpp::Node & node, RobotState & robot);

  // Merge a sighting: same class within merge_distance (or an unknown class) = same object. Returns its id.
  int32_t add_sighting(const Sighting & s);
  // A detected bin (map frame). Bins from the config file are never replaced.
  void add_bin(const std::string & bin_class, const Pose2D & pose);
  // AprilTag at a bin centre (map frame): sets the material of the nearest configured bin (tag id -> material
  // from the parameters) and moves it to the tag. When two bins are known the third takes the material left.
  // Returns false for a tag id without a material.
  bool confirm_bin_tag(int32_t tag_id, const Pose2D & tag);
  void set_frontier_source(FrontierSource * f) {frontiers_ = f;}
  // Object approaches (goal_for): turn the heading up to approach_turn to where the footprint stays off walls and
  // boxes from reach_x to reach_x + `lead` (path_planner.approach_lead) before the object (approach_heading).
  void set_approach_check(PoseFree free, double lead)
  {
    approach_free_ = std::move(free);
    approach_lead_ = lead;
  }
  // Footprint (and object radius) of the approach check: the heading keeps off the other recorded floor objects too.
  void set_approach_footprint(const TurnClearanceParams & p) {approach_fp_ = p;}
  // Room to turn at the approach pose (target_planner.approach_turn_room): goal_for prefers a heading whose approach
  // pose passes `room`, else takes the first that fits as before.
  void set_turn_room_check(PoseFree room) {turn_room_ = std::move(room);}
  // The planner's goal of the approach (approach_lead before the approach pose) is drive-free: goal_for prefers such
  // a heading over the first that only fits the footprint, which the planner refuses with "goal inside the drive
  // padding" (fake world 2026-12-11, p3_random seed 1: a bottle between a wall and two boxes, a few degrees fit).
  void set_reach_check(PoseFree reach) {reach_ = std::move(reach);}
  // Last path the tracker followed (blocking_object looks along it).
  void set_last_path(const nav_msgs::msg::Path & path) {last_path_ = path;}
  // Move an object to a fresh observation (pick re-observation, C1).
  void update_position(int32_t object_id, double x, double y);

  std::optional<FloorObject> object(int32_t id) const;
  std::optional<RecycleBin> bin(int32_t index) const;
  // /mission/objects, /mission/bins (dashboards, team request 2026-12-10): every record as it is now, bins in index
  // order with their bin-front look done or not.
  std::vector<FloorObject> all_objects() const;
  const std::vector<RecycleBin> & all_bins() const {return bins_;}
  std::vector<bool> bins_checked() const;
  int32_t held_object() const {return held_;}
  // Recorded objects lying on the floor where they were seen (not lost, picked, placed or held): the ones a turn on
  // the spot could sweep (turn_clearance.hpp).
  std::vector<ClearanceObject> floor_objects() const;
  // An object that blocks S1 because its class is unclear (F11), nearest first; -1 if none.
  int32_t unclear_object() const override;
  size_t objects_found() const;

  // Goal pose of a task with its current attempt (approach direction variant).
  std::optional<Pose2D> goal_for(const Task & t) const;
  // The object being approached: left out of the camera layer (its approach pose stands inside its padding).
  void set_active_object(int32_t id) {active_ = id;}
  // Camera layer of the planning grid (plan 5-2): floor objects that are obstacles now (map frame).
  std::vector<std::pair<double, double>> obstacle_objects() const;
  // Called by planning_master's tick (home pose once TF is up).
  void tick();

  // MissionQueries
  bool has_pickable_object() const override;
  Task next_object_task() const override;
  Task object_task(int32_t object_id) const override;
  bool knows_bin_for_held_object() const override;
  Task bin_task() const override;
  // Straight move from `robot` to the placing pose (bin_distance from the bin, along the robot's heading): + forward,
  // - backward (m). The bin pose moves to the tag once it is read, so this is measured, not the waypoint difference.
  double bin_drive_in(const Pose2D & robot, int32_t bin_index) const;
  bool bin_from_config(int32_t bin_index) const override;
  bool viewpoints_left(size_t index) const override;
  Task viewpoint_task(size_t index) const override;
  bool gripper_holds_object() const override;
  void mark_unreachable(int32_t object_id, const std::string & why) override;
  void mark_detected(int32_t object_id) override;
  // Forgets the coverage where the object may lie now (lost_area.hpp, target_planner.lost_*).
  void object_lost(int32_t object_id, LostCause cause) override;
  void mark_picked(int32_t object_id) override;
  void mark_placed(int32_t object_id) override;
  void forget_bin(int32_t bin_index) override;
  size_t viewpoint_count() const override {return viewpoints_.size();}
  bool bins_confirmed() const override;
  Task bin_check_task() const override;
  void mark_bin_checked(int32_t bin_index) override {checked_bins_.insert(bin_index);}
  void retry_bin_checks() override;
  bool infer_missing_bin() override;
  bool recheck_bin(int32_t bin_index) override;
  bool all_objects_found() const override;
  Task on_route_object_task() const override;
  int32_t blocking_object(const Task & t, bool include_unpickable = false) const override;
  void mark_dropped(int32_t object_id) override;
  bool frontier_left() const override;
  Task frontier_task() const override;
  void skip_frontier(const Task & t, FrontierSkip why) override;
  void remember_home() override;
  bool home_known() const override {return home_.has_value();}
  Task home_task() const override;

  // Bin class that takes an object class ("can" -> "can", "bottle" -> "plastic", "carton" -> "paper").
  static std::string bin_class_for(const std::string & object_class);

private:
  bool pickable(const FloorObject & o) const;
  int32_t bin_index_for(const std::string & object_class) const;
  double distance_to_robot(double x, double y) const;
  double variant(uint8_t attempt) const;
  void infer_last_bin();
  bool infer_from_other_two(const char * why);
  void found_again(int32_t object_id);   // a lost object has a fresh position: not lost any more

  rclcpp::Node & node_;
  RobotState & robot_;
  std::map<int32_t, FloorObject> objects_;
  std::set<int32_t> lost_;               // position no longer valid (moved, dropped): wait for a new sighting
  std::vector<RecycleBin> bins_;         // index = bin id in tasks
  std::vector<bool> bin_valid_;
  std::vector<Pose2D> viewpoints_;
  std::vector<double> variants_;         // approach direction offsets [rad] by attempt
  PoseFree approach_free_;               // set_approach_check
  double approach_lead_{0.12};
  TurnClearanceParams approach_fp_;      // set_approach_footprint
  PoseFree turn_room_;                   // set_turn_room_check
  PoseFree reach_;                       // set_reach_check
  double approach_turn_{M_PI / 4.0};     // rad: farthest an approach heading is turned to fit (0 = off)
  int32_t next_id_{1};
  int32_t held_{-1};
  int32_t active_{-1};
  double reach_x_{0.16};
  double reach_left_{0.0};   // object this far left of base_link at the pick pose (VLA 2026-12-12: 0.035, jaw occlusion)
  bool unknown_objects_block_{true};   // false: class "unknown" records are not obstacles (real maze 2026-12-10: wall
                                       // bases and box edges recorded as unknown closed every path)
  std::set<int32_t> bin_read_;   // bins whose tag is read (indices of bin_poses); empty: all. The rest is inferred
  bool infer_last_bin_{true};   // false: the third bin also has to show its tag (mission order 2026-12-10)
  double bin_distance_{0.25};
  double merge_distance_{0.05};
  double obstacle_radius_{0.05};
  double active_obstacle_radius_{0.03};   // the object being approached (can 0.026 m)
  double bin_match_radius_{0.5};
  double bin_check_distance_{0.50};      // stand this far from a bin centre to read its tag, facing it
  std::map<int32_t, std::pair<double, double>> bin_offset_;  // per bin: tag minus configured place (x, y)
  std::map<int32_t, Pose2D> tag_waypoint_;  // per bin: where the robot stood when it read the tag (place goal)
  std::set<int32_t> checked_bins_;
  double bin_check_retry_extra_{0.10};   // m farther from the bin on the F30 retry look (S17, L10)
  bool bin_check_retry_{false};
  bool one_per_class_{true};
  double route_pick_detour_{0.5};
  double block_radius_{0.25};
  double block_detour_{0.3};
  double drop_x_{0.16};
  LostAreaParams lost_area_;             // where a lost object may lie (object_lost)
  nav_msgs::msg::Path last_path_;
  std::map<int32_t, std::string> tag_classes_;  // AprilTag id -> bin material
  std::optional<Pose2D> home_;
  std::optional<Pose2D> home_param_;
  bool home_pending_{false};             // no pose at the start: the first pose to come is the start
  FrontierSource * frontiers_{nullptr};
};

}  // namespace logicat_mission
