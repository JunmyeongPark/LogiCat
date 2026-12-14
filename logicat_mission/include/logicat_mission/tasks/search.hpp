// search: observation pose, joint1 scan, Detect per step, camera pose from the floor plane, map registration.
// docs 4.4. Base stands still. While bins are searched (detect_bins), a few more steps in the bin-look pose
// follow: the observation pose looks too steeply down to read a bin tag farther than ~0.5 m (2026-12-04). Result: Event SearchResult with fault
//   ""  objects or bins registered (the state machine decides S1 / S2 / S5 / S6),
//   F10 nothing seen, F11 only unclear objects (object_id = nearest), F12 no floor plane in any step,
//   an H code from the perception (H03), or Error (Detect server missing, arm failed).
#pragma once

#include <cmath>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "logicat_interfaces/action/detect.hpp"
#include "logicat_mission/tasks/floor_geometry.hpp"
#include "logicat_mission/planning/action_call.hpp"
#include "logicat_mission/planning/planning_io.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "logicat_mission/tasks/arm_motion.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

// Full: arm scan in the observation pose (+ bin-look steps while bins are searched); used when an object was lost
// while picking. Narrow: a few angles in front (K1, looking again from close by). TagOnly: one look in the bin-look
// pose straight ahead, in front of a bin, to read its tag.
enum class ScanMode : uint8_t {Full, Narrow, TagOnly};
// Which camera pose a view was taken in (coverage polygon).
// High: the raised look pose (arm.bin_look_pose), only when its polygon is known (set_high_view).
enum class ViewKind : uint8_t {Observe, Drive, High, None};

class Search
{
public:
  Search(rclcpp::Node & node, EventSink sink, RobotState & robot, ArmMotion & arm, TargetPlanner & targets,
    PlanningIO & io);

  // tag_joint1: joint1 of the TagOnly look (a bin beside the robot, bin_side_stops), 0 = straight ahead
  void start(uint64_t request_id, bool detect_bins, ScanMode mode, double tag_joint1 = 0.0);
  // Register one Detect result (objects, bin tags) taken in a `view` pose; marks coverage for Observe / Drive.
  // Returns false without a floor plane or TF. Also used for the detections while driving (planning_master).
  bool register_result(const logicat_interfaces::action::Detect::Result & r, ViewKind view, bool detect_bins);
  void cancel();
  size_t step() const {return step_;}
  size_t total_steps() const {return plan_.size();}
  const std::vector<std::string> & found() const {return found_;}
  // Called for every scan step with a valid floor plane (coverage map of the explore phase).
  using ViewCallback = std::function<void(const geometry_msgs::msg::TransformStamped &, ViewKind)>;
  void set_view_callback(ViewCallback cb) {view_cb_ = std::move(cb);}
  // True when a map wall or a LiDAR obstacle (box) lies near (x, y): an "unknown" sighting there is the foot of the
  // wall or box, not a floor object (real maze 2026-12-10), and is not recorded. Unset = record everything.
  void set_wall_check(std::function<bool(double, double)> cb) {wall_check_ = std::move(cb);}
  // A map wall (the map only, not LiDAR boxes) within search.map_wall_margin: any sighting there is the wall's foot,
  // whatever class, like the bin zone (user 2026-12-13 16:3x). Unset = off.
  void set_map_wall_check(std::function<bool(double, double)> cb) {map_wall_check_ = std::move(cb);}
  bool at_map_wall(double x, double y) const {return map_wall_check_ && map_wall_check_(x, y);}

  // Sighting inside a bin's box (+ margin), or with search.bin_row_zone anywhere in the strip the bins stand in
  // (between them too: no object is placed between bins, user 2026-12-13).
  bool in_bin_zone(double x, double y) const;
  // A scan step at joint1 is kept only when this says yes (search.skip_seen_min_area: it would show enough unseen
  // floor; user 2026-12-13: no second look at floor already seen). Empty = every step.
  // The filter gives the unseen floor [m^2] a step's view would show; steps below step_min_area_ are skipped, but at
  // least the best step is always kept (2026-12-13: all skipped left frontiers marked visited and unexplored).
  // The filter's second argument: the step is in the raised look pose (search.high_look_angles_deg); it returns a
  // negative area when that view is not known (the step is kept).
  void set_step_filter(std::function<double(double, bool)> f, double min_area)
  {
    step_filter_ = std::move(f);
    step_min_area_ = min_area;
  }
  // search.reject_unknown: a whole (not cut) detection the VLM did not call can / bottle / carton is no object: not
  // recorded, a recorded unknown there removed, the spot remembered (reject_radius) so later views, re-looks and
  // LiDAR-blob looks skip it (user 2026-12-13).
  bool rejected(double x, double y) const;
  // search.edge_candidates (user 2026-12-13): a can / bottle / carton cut by the image border farther than
  // edge_recheck_range is not looked at again from here but handed out as a candidate (map x, y): the robot goes there
  // (planning_master forgets the floor around it) and scans; nothing found there = an empty area (add_empty_area).
  std::vector<std::pair<double, double>> take_edge_candidates() {return std::exchange(edge_candidates_, {});}
  void add_empty_area(double x, double y, double radius) {rejected_.push_back({x, y, radius});}
  // search.drive_relook (user 2026-12-13): after a drive view (register_result, ViewKind::Drive), the joint1 and
  // camera-raise to look again at the first object cut by the image border in it (as add_rechecks), if any.
  std::optional<std::pair<double, bool>> drive_relook(const logicat_interfaces::action::Detect::Result & r) const;
  // One stopped look at joint1 (raised or not), objects recorded as a re-look (no 1 s wait); done() instead of a
  // SearchResult event (the mission stays in PATH_TRACKING meanwhile).
  void start_relook(uint64_t request_id, double joint1, bool raise, std::function<void()> done);
  // Scans finished so far and where the robot stood at the last one (edge candidate checks).
  uint64_t scans_done() const {return scans_done_;}
  std::optional<Pose2D> last_scan_pose() const {return last_scan_pose_;}
  // The coverage polygon of the raised look pose is known: its views mark coverage (ViewKind::High).
  void set_high_view(bool known) {high_view_ = known;}

private:
  using Detect = logicat_interfaces::action::Detect;
  void next_step();
  void detect();
  void on_detect(const Detect::Result & r);
  void finish();
  void report(const FaultCode & fault, int32_t object_id);
  void error(const std::string & detail);

  rclcpp::Node & node_;
  EventSink sink_;
  RobotState & robot_;
  ArmMotion & arm_;
  TargetPlanner & targets_;
  PlanningIO & io_;
  uint64_t detect_token_{0};
  uint64_t settle_token_{0};
  std::vector<double> angles_;          // rad
  std::vector<double> narrow_angles_;   // rad
  double settle_{0.5};
  int frames_{0};
  PlaneLimits plane_limits_;   // perception.plane_max_tilt_deg / plane_max_height_error

  uint64_t request_id_{0};
  bool running_{false};
  bool detect_bins_{false};
  struct Step
  {
    double joint1{0.0};
    bool bin_look{false};
    bool recheck{false};   // added to look again at an object cut by the image border
    bool sweep{false};     // search.sweep: from joint1 the arm turns on to sweep_end while Detect runs back to back
    double sweep_end{0.0};
  };
  // search.sweep (user 2026-12-13: a stop per direction made each frontier too slow): Full scans turn joint1 in one
  // move over the kept angles, detecting all the way (1 frame per Detect), in the observation pose and then back in
  // the raised pose (search.high_look_angles_deg). Bin-tag looks stay stopped steps. Off = one stop per angle.
  bool sweep_{false};
  bool sweeping_{false};         // the sweep move is running
  bool sweep_detecting_{false};  // a Detect of the sweep is in flight
  // Frames reach the laptop 1-2 s late: after the move ends, Detect goes on until a frame taken after that (at most
  // sweep_tail_max s), so the end of the sweep is seen too.
  double sweep_done_at_{0.0};    // node clock [s] when the move ended, 0 = still moving
  double sweep_tail_max_{3.0};
  bool sweep_slow_{false};       // search.sweep_slow: the sweep move at control's arm.slow_speed (POSE "<name>_slow")
  void start_sweep();
  void plan_sweep(const std::vector<double> & angles, bool high);
  // search.recheck_partial: this many extra looks per scan, turned to objects cut by the image border (joint1 to its
  // side, the raised bin_look pose when cut at the top edge); 0 = off (user 2026-12-13)
  int recheck_partial_{0};
  double recheck_max_px_{20000.0};   // bbox area above this: a wall or partition, not looked at again
  int rechecks_{0};
  bool stop_on_object_{false};   // search.pick_on_sight: end the scan after the step that recorded a decided object
  size_t decided_seen_{0};
  bool tag_only_{false};
  // joint1: where the arm was when the image was taken (sweep, from TF); NaN = the step's own joint1
  void add_rechecks(const Detect::Result & r, double joint1 = std::nan(""));
  // register_result: detections of the last result worth a re-look: cut by the border, or whole but not yet seen for
  // persist_min (a sweep frame shows it once), and not at a map wall / LiDAR obstacle (the foot of a wall cut at the
  // top edge, user 2026-12-13)
  std::vector<size_t> recheck_idx_;
  std::optional<double> joint1_at(const Detect::Result & r) const;
  std::vector<Step> plan_;
  std::vector<double> bin_angles_;      // rad
  bool tag_look_observe_{false};        // TagOnly look in observe_pose instead of bin_look_pose
  // search.high_look_angles_deg: extra Full / Narrow scan steps in the raised bin_look_pose (sees farther), after the
  // observation step at the same joint1. Empty = off (user 2026-12-13: fewer short hops between frontiers).
  std::vector<double> high_angles_;     // rad
  bool high_view_{false};
  size_t step_{0};
  size_t valid_steps_{0};
  size_t objects_seen_{0};
  size_t bins_seen_{0};
  std::vector<std::string> found_;
  ViewCallback view_cb_;
  std::function<bool(double, double)> wall_check_;
  std::function<bool(double, double)> map_wall_check_;

  // Not recorded: sightings inside a bin's box (its walls and rim look like objects, real maze 2026-12-11).
  double bin_half_depth_{0.15};   // m, along the direction the robot faces to place (bin_poses yaw)
  double bin_half_width_{0.13};   // m, across it
  double bin_zone_margin_{0.05};  // m added on every side
  bool bin_row_zone_{false};      // search.bin_row_zone: one strip over all bins
  // search.bin_zone_front: the zone reaches this much further toward the room (bin front taken for an object,
  // user 2026-12-13 16:2x)
  double bin_zone_front_{0.10};
  // An object is recorded only once it has been seen at the same place (persist_radius) over persist_min seconds
  // (image stamps): a single wrong frame does not become an obstacle. 0 = off.
  struct Pending {double x, y, first, last;};
  bool persisted(double x, double y, double stamp);
  std::vector<Pending> pending_;
  double persist_min_{1.0};
  double persist_radius_{0.08};
  double persist_forget_{3.0};    // s: a candidate not seen again for this long is dropped
  // search.persist_partial_only: a whole object of a decided class is recorded at first sight (no persist_min wait);
  // the wait and the re-look stay for objects cut by the image border (user 2026-12-13: 25 s at one frontier)
  bool persist_partial_only_{false};
  bool reject_unknown_{false};
  bool remember_unknown_{false};   // search.remember_unknown: an unknown marks its spot "no object" (off: forgotten)
  double recheck_known_radius_{0.20};   // search.recheck_known_radius [m]
  bool near_recorded(double x, double y) const;
  std::function<double(double, bool)> step_filter_;
  std::function<void()> relook_done_;
  double step_min_area_{0.0};
  double reject_radius_{0.08};
  struct Area {double x, y, r;};
  std::vector<Area> rejected_;   // VLM "no object" spots (reject_radius) and empty edge-candidate areas
  bool edge_candidates_on_{false};
  double edge_recheck_range_{0.7};
  std::vector<std::pair<double, double>> edge_candidates_;
  uint64_t scans_done_{0};
  std::optional<Pose2D> last_scan_pose_;
  // search.mark_valid_views_only: a view whose floor plane failed (its objects dropped) is not counted as seen floor
  bool mark_valid_only_{false};
};

}  // namespace logicat_mission
