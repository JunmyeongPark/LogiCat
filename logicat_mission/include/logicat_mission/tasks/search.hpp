// search: observation pose, joint1 scan, Detect per step, camera pose from the floor plane, map registration.
// docs 4.4. Base stands still. While bins are searched (detect_bins), a few more steps in the bin-look pose
// follow: the observation pose looks too steeply down to read a bin tag farther than ~0.5 m (2026-12-04). Result: Event SearchResult with fault
//   ""  objects or bins registered (the state machine decides S1 / S2 / S5 / S6),
//   F10 nothing seen, F11 only unclear objects (object_id = nearest), F12 no floor plane in any step,
//   an H code from the perception (H03), or Error (Detect server missing, arm failed).
#pragma once

#include <functional>
#include <string>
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
enum class ViewKind : uint8_t {Observe, Drive, None};

class Search
{
public:
  Search(rclcpp::Node & node, EventSink sink, RobotState & robot, ArmMotion & arm, TargetPlanner & targets,
    PlanningIO & io);

  void start(uint64_t request_id, bool detect_bins, ScanMode mode);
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
  // Why a sighting of any class at (x, y) is not a floor object (inside a bin's area, on a LiDAR wall line), empty =
  // record it (planning_master, planning/sighting_filter.hpp). Unset = record everything.
  void set_reject_check(std::function<std::string(double, double)> cb) {reject_check_ = std::move(cb);}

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
  };
  std::vector<Step> plan_;
  std::vector<double> bin_angles_;      // rad
  bool tag_look_observe_{false};        // TagOnly look in observe_pose instead of bin_look_pose
  size_t step_{0};
  size_t valid_steps_{0};
  size_t objects_seen_{0};
  size_t bins_seen_{0};
  std::vector<std::string> found_;
  ViewCallback view_cb_;
  std::function<bool(double, double)> wall_check_;
  std::function<std::string(double, double)> reject_check_;
};

}  // namespace logicat_mission
