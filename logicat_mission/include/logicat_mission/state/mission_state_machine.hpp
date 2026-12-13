// Mission (lower) state machine, pure logic without ROS so the transition table can be unit tested.
// Transition table: docs/state-machine-design.md 9.2.3. Row IDs (G1, S1, ...) appear in Transition::row,
// in /mission/events and in the unit tests. Policies D1-D8 (9.7) follow the proposals.
#pragma once

#include <functional>
#include <optional>
#include <string>

#include "logicat_mission/state/mission_types.hpp"

namespace logicat_mission
{

// Questions the guards ask about the world, and the bookkeeping the transitions trigger.
// planning_master answers from target_planner; tests answer from a fake.
class MissionQueries
{
public:
  virtual ~MissionQueries() = default;
  virtual bool has_pickable_object() const = 0;          // CONFIRMED, class known, not UNREACHABLE
  virtual int32_t unclear_object() const = 0;            // nearest object whose class is unclear, -1 if none
  virtual Task next_object_task() const = 0;             // nearest pickable object
  virtual Task object_task(int32_t object_id) const = 0; // approach task for this object
  virtual bool knows_bin_for_held_object() const = 0;
  virtual Task bin_task() const = 0;                     // bin for the held object
  virtual bool bin_from_config(int32_t bin_index) const = 0;
  virtual bool viewpoints_left(size_t index) const = 0;
  virtual Task viewpoint_task(size_t index) const = 0;
  virtual bool gripper_holds_object() const = 0;         // measured (D7)
  virtual void mark_unreachable(int32_t object_id, const std::string & why) = 0;
  virtual void mark_detected(int32_t object_id) = 0;     // moved, dropped or fell: position must be found again
  // After mark_detected, when the object may now lie somewhere else: the floor around where it may be counts as not
  // seen again, so the camera looks there again (coverage, frontier goals). Only for failures that can move an object.
  virtual void object_lost(int32_t object_id, LostCause cause) = 0;
  virtual void mark_picked(int32_t object_id) = 0;
  virtual void mark_placed(int32_t object_id) = 0;
  virtual void forget_bin(int32_t bin_index) = 0;
  // Mission flow (docs/mission-flow.md)
  virtual size_t viewpoint_count() const = 0;            // route viewpoints (objects are recorded on the way)
  virtual bool bins_confirmed() const = 0;               // every bin has its material (AprilTag)
  // Front of the nearest bin whose tag is not read yet (SearchViewpoint, target_id kBinCheck + bin), bins not
  // checked yet first; target_id -1 when every bin has its material.
  virtual Task bin_check_task() const = 0;
  virtual void mark_bin_checked(int32_t bin_index) = 0;  // scanned there (or could not get there)
  // This bin has its material (its tag was read, or inferred): a look at its front is not needed any more (K15).
  virtual bool bin_material_known(int32_t /*bin_index*/) const {return false;}
  // F30 policy (b): the bin fronts are looked at once more, from farther (S17, L10); the checked ones count again.
  virtual void retry_bin_checks() {}
  // S18: the last bin front could not be reached and read: give it the material the other two tags leave
  // (target_planner.infer_last_bin false reads every tag while it can). True when every bin now has its material.
  virtual bool infer_missing_bin() {return false;}
  // L10: read this bin's tag again from its front (its material is forgotten until then). False when the material
  // does not come from a tag (bin_classes in the config): nothing to read again.
  virtual bool recheck_bin(int32_t /*bin_index*/) {return false;}
  virtual bool all_objects_found() const = 0;            // one object of every class recorded
  // Legacy route-pick query retained for the target planner; the route phase no longer picks objects (PR #18).
  virtual Task on_route_object_task() const = 0;
  // Recorded pickable object (not held) that blocks the way to the goal of `t`: on the last planned path, or with
  // a small detour on the way to the goal. -1 if none (P9, X1). With `include_unpickable`, objects marked
  // UNREACHABLE count too (F42).
  virtual int32_t blocking_object(const Task & t, bool include_unpickable = false) const = 0;
  // The held object was put down on the floor in front of the robot: on the floor again, position known.
  virtual void mark_dropped(int32_t object_id) = 0;
  virtual bool frontier_left() const = 0;                // unexplored floor worth driving to
  virtual Task frontier_task() const = 0;                // SearchViewpoint with target_id -1
  virtual void skip_frontier(const Task & t, FrontierSkip why) = 0;  // P4 / K4: do not offer it again
  virtual void remember_home() = 0;                      // start pose, called once at the first start
  virtual bool home_known() const = 0;
  virtual Task home_task() const = 0;
};

// The transition taken. planning_master cancels running requests if asked, logs it and runs the entry
// action of `to` (also when to == from: "again").
struct Transition
{
  uint8_t from{MissionState::WAIT};
  uint8_t to{MissionState::WAIT};
  std::string row;     // e.g. "S1"
  std::string reason;
  bool cancel_requests{false};
  bool run_entry{true};  // false for R2-R4: stay in FAULT without another recovery
};

class MissionStateMachine
{
public:
  MissionStateMachine(MissionQueries & queries, MissionLimits limits = MissionLimits());

  uint8_t state() const {return state_;}
  const MissionContext & context() const {return ctx_;}
  MissionContext & context() {return ctx_;}
  const MissionLimits & limits() const {return limits_;}

  // Apply one event. Returns the transition taken, or nothing when the event is ignored
  // (no matching row, or a result of an older request: rule 9.2.2-1).
  std::optional<Transition> handle(const Event & e);

  // X4 allowed: holding a known object that was not put down to make room for a turn before (once per object, so
  // putting it down and picking it up again cannot repeat). planning_master asks before it sends put_down.
  bool may_put_down_to_turn() const;

private:
  std::optional<Transition> go(uint8_t to, const std::string & row, const std::string & reason, bool cancel = false);
  std::optional<Transition> fault(
    const std::string & code, const std::string & detail, const std::string & row, bool cancel = true);
  void set_task(const Task & t);
  void set_retreat(AfterRetreat after);

  // Shared tails of several rows
  std::optional<Transition> to_bin_or_search(const std::string & row, const std::string & reason);
  std::optional<Transition> next_object_or_search(const std::string & row, const std::string & reason);
  std::optional<Transition> usable_target_or_viewpoint(const std::string & row);
  std::optional<Transition> next_viewpoint_or_done(const std::string & row, const std::string & reason);
  std::optional<Transition> plan_failed(const std::string & row, const std::string & why);
  std::optional<Transition> cannot_grasp(const std::string & row, const std::string & why);
  std::optional<Transition> unclear_object(int32_t object_id, const std::string & row);
  std::optional<Transition> after_retreat(const std::string & row, const std::string & what = "retreated");
  // Without scanning at stops: what to do next from what was recorded while driving (unclear object first).
  // row (the event that decides, e.g. L3) labels an S1 / S2 outcome.
  std::optional<Transition> decide(const std::string & row);
  void update_phase();
  std::optional<Transition> to_bin_view(const std::string & row, const std::string & reason);
  // Bin tags still not read: one more bin-front look (S17, limits.bin_view_retries), else F30 (`row`, no recovery).
  std::optional<Transition> bin_view_retry_or_f30(const std::string & row, const std::string & reason);
  std::optional<Transition> explore_or_home(const std::string & row, const std::string & reason);

  std::optional<Transition> handle_global(const Event & e);
  std::optional<Transition> handle_wait(const Event & e);
  std::optional<Transition> handle_search(const Event & e);
  std::optional<Transition> handle_planning(const Event & e);
  std::optional<Transition> handle_tracking(const Event & e);
  std::optional<Transition> handle_pick(const Event & e);
  std::optional<Transition> handle_place(const Event & e);
  std::optional<Transition> handle_fault(const Event & e);

  MissionQueries & q_;
  MissionLimits limits_;
  uint8_t state_{MissionState::WAIT};
  MissionContext ctx_;
};

}  // namespace logicat_mission
