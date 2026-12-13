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
  // The map point lies in the view of the last camera view (margin inside the polygon, within max_range, not behind a
  // wall): an object there must show up. Also gives that camera's position (to look for objects hiding it).
  virtual bool visible_now(double /*px*/, double /*py*/, double /*margin*/, double /*max_range*/, double & /*cam_x*/,
    double & /*cam_y*/) const
  {
    return false;
  }
};

class TargetPlanner : public MissionQueries
{
public:
  TargetPlanner(rclcpp::Node & node, RobotState & robot);

  // Merge a sighting: same class within merge_distance (or an unknown class) = same object. Returns its id.
  int32_t add_sighting(const Sighting & s);
  // After one camera view (search, with a valid floor plane): `seen` = map positions of everything detected in it, of
  // any class, recorded or not. A recorded object that must show up in that view (visible_now) and has nothing seen
  // within unseen_match of it counts a miss; unseen_misses misses in a row over at least unseen_time seconds remove
  // it (it was a false detection or it is gone; user 2026-12-12). Not the object approached or held. Returns the
  // removed ids.
  std::vector<int32_t> check_unseen(const std::vector<std::pair<double, double>> & seen, double stamp);
  // Recorded "unknown" objects (not the active one) within r of (x, y) are removed: the VLM said it is no object.
  std::vector<int32_t> remove_unknown_near(double x, double y, double r);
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
  // Last path the tracker followed (blocking_object looks along it).
  void set_last_path(const nav_msgs::msg::Path & path) {last_path_ = path;}
  // Move an object to a fresh observation (pick re-observation, C1).
  void update_position(int32_t object_id, double x, double y);
  // The class seen up close at the pick check replaces the recorded one (pick.class_from_check, user 2026-12-13).
  void update_class(int32_t object_id, const std::string & object_class, uint8_t posture);
  // A failed blind pick: the long axis seen again replaces the recorded one (user 2026-12-13 16:1x).
  void update_yaw(int32_t object_id, double yaw, uint8_t posture);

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
  // Goals to plan to and pick from (PathPlanner::start_best): a lying object approached along its long axis gives one
  // per target_planner.lying_axis_offsets_deg around that heading (user 2026-12-12: -15..15 every 5, the path farthest
  // from obstacles wins), sorted by |offset|; anything else the one goal_for gives.
  std::vector<Pose2D> goal_candidates(const Task & t) const;
  // The object being approached: left out of the camera layer (its approach pose stands inside its padding).
  void set_active_object(int32_t id) {active_ = id;}
  // Position of the object being approached (set_active_object), if any.
  std::optional<std::pair<double, double>> active_xy() const
  {
    const auto it = objects_.find(active_);
    if (active_ < 0 || it == objects_.end()) {
      return std::nullopt;
    }
    return std::make_pair(it->second.pose.pose.position.x, it->second.pose.pose.position.y);
  }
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
  // joint1 [rad] that points the arm at this bin's centre from `r` (bins with a side stop, or every bin with
  // aim_arm_at_bins); nullopt otherwise (joint1 0 as before).
  std::optional<double> bin_look_joint1(int32_t bin_index, const Pose2D & r) const;
  // `p` within `radius` of a bin side stop (the pocket: no turning on the spot there, back out the lane).
  bool near_side_stop(const Pose2D & p, double radius) const;
  bool aim_arm_at_bins() const {return aim_arm_at_bins_;}
  // Move bin `i` to (x, y) (its facing kept); a tag-read bin's place waypoint moves with it.
  void set_bin_centre(int32_t i, double x, double y);
  // A look at this bin's front is done (tag not read) or its front was unreachable: the next look picks the next view
  // variant (bin_view_angles, bin_view_step).
  bool bin_material_known(int32_t bin_index) const override;
  void mark_bin_checked(int32_t bin_index) override
  {
    checked_bins_.insert(bin_index);
    ++bin_looks_[bin_index];
  }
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
  std::vector<double> lying_variants_;   // target_planner.lying_variants_deg (rad)
  PoseFree approach_free_;               // set_approach_check
  double approach_lead_{0.12};
  TurnClearanceParams approach_fp_;      // set_approach_footprint
  double approach_turn_{M_PI / 4.0};     // rad: farthest an approach heading is turned to fit (0 = off)
  int32_t next_id_{1};
  int32_t held_{-1};
  int32_t active_{-1};
  double reach_x_{0.16};
  bool lying_along_axis_{true};   // lying objects: approach along the long axis (goal_for)
  std::vector<double> lying_axis_offsets_{0.0};   // rad, goal_candidates
  bool unknown_objects_block_{true};   // false: class "unknown" records are not obstacles (real maze 2026-12-10: wall
  bool lost_objects_block_{false};   // target_planner.lost_objects_block: a lost object (C3) stays an obstacle at its last place
                                       // bases and box edges recorded as unknown closed every path)
  std::set<int32_t> bin_read_;   // bins whose tag is read (indices of bin_poses); empty: all. The rest is inferred
  bool infer_last_bin_{true};   // false: the third bin also has to show its tag (mission order 2026-12-10)
  // Bin-front views, one per look (user 2026-12-12: every bin must show its tag; one fixed spot kept missing it): look
  // k stands at bin_view_angles[k % n] [deg] off the bin's facing direction, looking at the bin centre, at
  // bin_check_distance + (k / n) * bin_view_step. Default [0] and 0: always the same spot (as before).
  std::vector<double> bin_view_angles_{0.0};
  double bin_view_step_{0.0};
  // Fixed tag-look stop per bin (target_planner.bin_side_stops: bin, x, y, yaw_deg, ...): for a bin in a pocket
  // (pa10 bin 2 between the right wall stub and the bin) the robot drives straight in along yaw, stops beside the
  // bin and turns the arm (joint1) to it instead of turning the base (user 2026-12-13).
  std::map<int32_t, Pose2D> side_stops_;
  // target_planner.aim_arm_at_bins: every tag look turns joint1 to the bin centre (wherever the robot stopped in front
  // of it), not only at side stops (user 2026-12-13). Default false = joint1 0 as before.
  bool aim_arm_at_bins_{false};
  double bin_keep_heading_{0.0};   // rad, target_planner.bin_keep_heading_deg (0 = face the bin)
  // target_planner.bins_on_wall: a read tag moves its bin along the wall only (flush, facing it); false = to the tag
  bool bins_on_wall_{false};
  double arm_axis_x_{-0.08};   // target_planner.arm_axis_x: joint1 axis in base_link [m]
  double joint1_max_{1.50};    // target_planner.joint1_max [rad], below control's +-1.52
  std::map<int32_t, int> bin_looks_;
  double bin_distance_{0.25};
  double merge_distance_{0.05};
  double same_spot_{0.10};
  double confirm_confidence_{0.7};   // target_planner.confirm_confidence: VLM score to record a class as decided   // target_planner.same_spot [m]: any class this close merges (0 = off)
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
  // check_unseen
  bool forget_unseen_{true};
  int unseen_misses_{3};
  double unseen_time_{1.0};          // s: the misses span at least this long
  double unseen_margin_{0.05};       // m inside the view polygon (an object radius), on top of coverage.view_margin
  double unseen_match_{0.12};        // m: a detection this close counts as seeing it
  double unseen_range_{0.8};         // m from the camera
  double unseen_shadow_{0.06};       // m: another recorded object this close to the line of sight may hide it
  std::map<int32_t, std::pair<int, double>> unseen_;   // id -> misses in a row, stamp of the first
};

}  // namespace logicat_mission
