// pick: wait until the base stands still, look at the object again, check it can be picked (planning decides), then
// ArmGoal PICK to control (IK now, a VLA policy later; plan 6-3), confirm with the gripper, ArmGoal POSE carry.
// Result: Event PickResult
//   stage Check:   reason NotFound / ClassUnknown / NotInReach (the object position is updated for C1),
//                  NoView (no floor plane or TF in the re-observation: the object was not checked, C13)
//   stage Execute: success, or the executor's fault (F20, F21, H01/H02); success with an empty gripper is F21
// or Error (server missing, base never still, arm failed).
#pragma once

#include <functional>
#include <map>
#include <set>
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

class Pick
{
public:
  Pick(rclcpp::Node & node, EventSink sink, RobotState & robot, ArmMotion & arm, TargetPlanner & targets,
    PlanningIO & io);

  void start(uint64_t request_id, int32_t object_id);
  // Pick at the recorded position without looking again (after the in-place correction, pick.pick_after_correct):
  // base still, then ArmGoal PICK at the object's map position seen from the robot now.
  void start_without_check(uint64_t request_id, int32_t object_id);
  // Object in base_link at the last pick check (NotInReach: the in-place correction uses it).
  std::pair<double, double> last_offset() const {return {last_bx_, last_by_};}
  // The last execute was the one blind try (always_try: object not confirmed / class unclear at the check). Its
  // failure means the recorded long axis was wrong (user 2026-12-13 16:1x): planning_master backs off and calls
  // recheck_after_blind(), whose check takes the fresh axis or ends in C3 (no second blind try for the object).
  bool last_was_blind() const {return last_blind_;}
  void recheck_after_blind(uint64_t request_id, int32_t object_id);
  // Search::in_bin_zone: detections there are not the object (a bottle in a bin, the bin front), and a record that
  // has moved there is gone (C3) (user 2026-12-13 16:2x)
  void set_bin_zone(std::function<bool(double, double)> f) {in_bin_zone_ = std::move(f);}
  void cancel();

private:
  using Detect = logicat_interfaces::action::Detect;
  void wait_still();
  void observe();
  void observe_at(double joint1);
  // pick.look_again_joint1_deg (user 2026-12-13): not found / class unknown at the check -> look again with joint1 aimed
  // at the recorded object plus each offset in turn (the arm shakes its head), before giving up (C3 / C6)
  bool look_again();
  std::vector<double> look_offsets_;
  size_t look_idx_{0};
  void check(const Detect::Result & r);
  void execute_recorded();
  void execute(const FloorObject & o, double bx, double by, double byaw);
  void report_check(CheckReason reason, const std::string & detail);
  void report_execute(bool success, const FaultCode & fault);
  void error(const std::string & detail);

  rclcpp::Node & node_;
  EventSink sink_;
  RobotState & robot_;
  ArmMotion & arm_;
  TargetPlanner & targets_;
  PlanningIO & io_;
  uint64_t detect_token_{0};
  uint64_t timer_token_{0};

  double reach_x_min_{0.13};
  double reach_x_max_{0.20};
  double reach_y_{0.05};
  // Standing objects (no long axis): execute_pick turns joint1 to them itself and pushes the TCP up to 8 cm, so a
  // wider check range hands them over without the in-place correction (user 2026-12-13). < 0 = reach_x_max / reach_y.
  double standing_reach_x_max_{-1.0};
  double standing_reach_y_{-1.0};
  double match_radius_{0.10};
  bool class_from_check_{false};   // pick.class_from_check: a decided class seen at the check replaces the record
  bool always_try_{false};         // pick.always_try: not found / class unclear / no view at the check -> pick anyway
  bool try_recorded();             // always_try: execute_recorded with the recorded yaw; false when off
  double still_time_{0.5};
  double still_timeout_{0.0};   // s, 0 = wait as long as it takes (no timeouts for now)
  double settle_{0.5};
  int frames_{0};
  PlaneLimits plane_limits_;
  double observe_joint1_{0.0};
  double grasp_height_ratio_{0.7};

  uint64_t request_id_{0};
  bool running_{false};
  int32_t object_id_{-1};
  rclcpp::Time wait_started_;
  double last_bx_{0.0};
  double last_by_{0.0};
  double last_yaw_{0.0};      // object yaw in the map at the last pick check
  bool skip_check_{false};
  std::set<int32_t> blind_tried_;   // objects that had their one blind try (always_try)
  std::set<int32_t> axis_cleared_;  // blind try failed: the next check replaces the recorded long axis
  bool last_blind_{false};
  std::function<bool(double, double)> in_bin_zone_;
};

}  // namespace logicat_mission
