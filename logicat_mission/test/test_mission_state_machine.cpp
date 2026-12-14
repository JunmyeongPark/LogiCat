// Unit tests of the mission state machine: one test per row of docs/state-machine-design.md 9.2.3
// (test names start with the row ID), plus policies D5/D8, stale results and a full 3-object run.
// Rows S11-S14, E1-E4, K12, K13: mission flow of docs/mission-flow.md (route to the bins first).
#include <gtest/gtest.h>

#include <set>
#include <vector>
#include <string>

#include "logicat_mission/state/mission_state_machine.hpp"

using namespace logicat_mission;
using MS = MissionState;

namespace
{

using LostList = std::vector<std::pair<int32_t, LostCause>>;

struct FakeQueries : MissionQueries
{
  bool pickable{false};
  int32_t next_id{7};
  bool bin_known{true};
  bool from_config{false};
  size_t viewpoints{2};
  bool gripper{false};
  std::set<int32_t> unreachable, detected, picked, placed, forgotten;

  bool has_pickable_object() const override {return pickable;}
  int32_t unclear{-1};
  int32_t unclear_object() const override {return unclear;}
  Task next_object_task() const override {return object_task(next_id);}
  Task object_task(int32_t id) const override
  {
    Task t;
    t.kind = TaskKind::Object;
    t.target_id = id;
    return t;
  }
  bool knows_bin_for_held_object() const override {return bin_known;}
  Task bin_task() const override
  {
    Task t;
    t.kind = TaskKind::Bin;
    t.target_id = 1;
    return t;
  }
  bool bin_from_config(int32_t) const override {return from_config;}
  bool viewpoints_left(size_t i) const override {return i < viewpoints;}
  Task viewpoint_task(size_t i) const override
  {
    Task t;
    t.kind = TaskKind::SearchViewpoint;
    t.target_id = static_cast<int32_t>(i);
    return t;
  }
  bool gripper_holds_object() const override {return gripper;}
  void mark_unreachable(int32_t id, const std::string &) override {unreachable.insert(id);}
  void mark_detected(int32_t id) override {detected.insert(id);}
  LostList lost;   // object_lost calls: the coverage forgotten around a lost object
  void object_lost(int32_t id, LostCause c) override {lost.emplace_back(id, c);}
  void mark_picked(int32_t id) override {picked.insert(id);}
  void mark_placed(int32_t id) override {placed.insert(id);}
  void forget_bin(int32_t i) override {forgotten.insert(i);}

  // Mission flow. Defaults keep the original table: bins known from the start, no frontier, no home.
  bool bins_ok{true};
  bool all_found{false};
  bool on_route{true};       // a pickable object lies on the way to the bins
  int32_t blocker{-1};       // recorded object on the last path
  std::set<int32_t> dropped;
  size_t frontiers{0};
  size_t skipped_frontiers{0};
  size_t visited_frontiers{0};   // of skipped_frontiers, K4 (the rest P4)
  bool home{false};
  int remembered{0};
  size_t viewpoint_count() const override {return viewpoints;}
  bool bins_confirmed() const override {return bins_ok;}
  int bins_unread{3};          // bins whose tag is not read (bin_check_task offers kBinCheck + 0 while any)
  std::vector<int32_t> checked;
  Task bin_check_task() const override
  {
    Task t;
    t.kind = TaskKind::SearchViewpoint;
    t.target_id = bins_unread > 0 ? kBinCheck : -1;
    return t;
  }
  void mark_bin_checked(int32_t i) override {checked.push_back(i);}
  std::set<int32_t> read_bins;   // bins whose material is known (K15)
  bool bin_material_known(int32_t i) const override {return read_bins.count(i) > 0;}
  int bin_check_retries{0};    // retry_bin_checks calls (S17, L10)
  void retry_bin_checks() override {++bin_check_retries;}
  bool infer_ok{false};        // two tags read: infer_missing_bin gives the third (S18)
  bool infer_missing_bin() override
  {
    if (infer_ok) {
      bins_ok = true;
    }
    return infer_ok;
  }
  bool tag_bins{false};        // bin materials come from tags (L10 may read one again)
  std::set<int32_t> rechecked;
  bool recheck_bin(int32_t i) override
  {
    if (tag_bins) {
      rechecked.insert(i);
    }
    return tag_bins;
  }
  bool all_objects_found() const override {return all_found;}
  int32_t unpickable_blocker{-1};   // an UNREACHABLE object on the way (F42)
  int32_t blocking_object(const Task &, bool include_unpickable = false) const override
  {
    return blocker >= 0 ? blocker : include_unpickable ? unpickable_blocker : -1;
  }
  void mark_dropped(int32_t id) override {dropped.insert(id);}
  Task on_route_object_task() const override
  {
    return on_route && pickable ? object_task(next_id) : Task{};
  }
  bool frontier_left() const override {return frontiers > 0;}
  Task frontier_task() const override
  {
    Task t;
    t.kind = TaskKind::SearchViewpoint;
    t.target_id = -1;
    return t;
  }
  void skip_frontier(const Task &, FrontierSkip why) override
  {
    ++skipped_frontiers;
    visited_frontiers += why == FrontierSkip::Visited;
    if (frontiers > 0) {
      --frontiers;
    }
  }
  void remember_home() override {++remembered;}
  bool home_known() const override {return home;}
  Task home_task() const override
  {
    Task t;
    t.kind = TaskKind::Home;
    return t;
  }
};

class MissionSM : public ::testing::Test
{
protected:
  FakeQueries q;
  // The transition-table tests were written for three approach directions (0, +30, -30 deg).
  static MissionLimits table_limits()
  {
    MissionLimits l;
    l.plan_attempts = 3;
    l.back_further = 0;   // P11 has its own tests (BackFurther)
    return l;
  }
  MissionSM() = default;
  explicit MissionSM(const MissionLimits & l)
  : sm{q, l} {}
  MissionStateMachine sm{q, table_limits()};

  Event ev(EventType t, Module m = Module::None)
  {
    Event e;
    e.type = t;
    e.module = m;
    e.request_id = sm.context().request_id;
    return e;
  }
  Event search(const std::string & code = "", int32_t object = -1)
  {
    auto e = ev(EventType::SearchResult, Module::Search);
    e.fault.code = code;
    e.object_id = object;
    return e;
  }
  Event plan(bool found, uint16_t nav2 = 0)
  {
    auto e = ev(EventType::PlanResult, Module::Plan);
    e.path_found = found;
    e.nav2_error = nav2;
    return e;
  }
  Event track(TrackOutcome o)
  {
    auto e = ev(EventType::TrackResult, Module::Track);
    e.track = o;
    return e;
  }
  Event pick_check(CheckReason r)
  {
    auto e = ev(EventType::PickResult, Module::Pick);
    e.stage = CheckStage::Check;
    e.reason = r;
    return e;
  }
  Event pick_exec(bool ok, const std::string & code = "")
  {
    auto e = ev(EventType::PickResult, Module::Pick);
    e.stage = CheckStage::Execute;
    e.success = ok;
    e.fault.code = code;
    return e;
  }
  Event place_exec(bool ok, const std::string & code = "")
  {
    auto e = ev(EventType::PlaceResult, Module::Place);
    e.stage = CheckStage::Execute;
    e.success = ok;
    e.fault.code = code;
    return e;
  }
  Event recovery(bool ok)
  {
    auto e = ev(EventType::RecoveryResult, Module::Recovery);
    e.success = ok;
    return e;
  }

  // Applies the event, checks the row and the new state.
  void expect(const Event & e, const std::string & row, uint8_t state)
  {
    auto t = sm.handle(e);
    ASSERT_TRUE(t.has_value()) << "expected row " << row;
    EXPECT_EQ(t->row, row);
    EXPECT_EQ(sm.state(), state) << "row " << row << " led to " << mission_state_name(sm.state());
  }

  // Shortcuts to reach a state.
  void to_search() {expect(ev(EventType::HwRun), "W3", MS::SEARCH);}
  void to_planning_object()
  {
    to_search();
    q.pickable = true;
    expect(search(), "S1", MS::PATH_PLANNING);
  }
  void to_tracking_object()
  {
    to_planning_object();
    expect(plan(true), "P1", MS::PATH_TRACKING);
  }
  void to_pick()
  {
    to_tracking_object();
    expect(track(TrackOutcome::Arrived), "K2", MS::PICK);
  }
  void to_retreat_holding()   // picked; no retreat since 2026-12-09: straight to planning the way to the bin
  {
    to_pick();
    expect(pick_exec(true), "C7", MS::PATH_PLANNING);
  }
  void to_place()
  {
    to_retreat_holding();
    expect(plan(true), "P1", MS::PATH_TRACKING);
    expect(track(TrackOutcome::Arrived), "K3", MS::PLACE);
  }
  void to_fault_f41()
  {
    to_tracking_object();
    for (int i = 0; i < 2; ++i) {
      expect(ev(EventType::TrackStuck, Module::Track), "K6", MS::PATH_PLANNING);
      expect(plan(true), "P1", MS::PATH_TRACKING);
    }
    expect(ev(EventType::TrackStuck, Module::Track), "K9", MS::FAULT);
  }
};

}  // namespace

// ---- global and WAIT ----

TEST_F(MissionSM, G1_hardware_leaves_run_keeps_context)
{
  to_retreat_holding();
  auto t = sm.handle(ev(EventType::HwNotRun));
  ASSERT_TRUE(t);
  EXPECT_EQ(t->row, "G1");
  EXPECT_TRUE(t->cancel_requests);
  EXPECT_EQ(sm.state(), MS::WAIT);
  EXPECT_TRUE(sm.context().holding);
}

TEST_F(MissionSM, G2_drop_while_carrying)
{
  to_retreat_holding();
  expect(ev(EventType::GripLost), "G2", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F22_DROPPED);
  EXPECT_FALSE(sm.context().holding);
  EXPECT_TRUE(q.detected.count(7));
  EXPECT_EQ(q.lost, (LostList{{7, LostCause::DroppedCarrying}}));   // fell near the robot: look there again
}

TEST_F(MissionSM, G3_reset_from_any_state_clears_context)
{
  to_pick();
  expect(ev(EventType::MissionReset), "G3", MS::WAIT);
  EXPECT_EQ(sm.context().task.kind, TaskKind::None);
  EXPECT_EQ(sm.context().objects_goal, 3);
}

TEST_F(MissionSM, W1_goal_already_reached)
{
  sm.context().objects_placed = 3;
  expect(ev(EventType::HwRun), "W1", MS::DONE);
}

TEST_F(MissionSM, W2_resume_holding_measured_gripper)
{
  q.gripper = true;  // D7: measured, the context says not holding
  expect(ev(EventType::HwRun), "W2", MS::PATH_PLANNING);
  EXPECT_TRUE(sm.context().holding);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
}

TEST_F(MissionSM, W2_holding_but_bin_unknown_searches_bins)
{
  q.gripper = true;
  q.bin_known = false;
  expect(ev(EventType::HwRun), "W2", MS::SEARCH);
  EXPECT_TRUE(sm.context().search_bins);
}

TEST_F(MissionSM, W3_start)
{
  to_search();
}

// ---- SEARCH ----

TEST_F(MissionSM, S1_object_found) {to_planning_object();}

TEST_F(MissionSM, S2_holding_and_bin_known)
{
  q.gripper = true;
  q.bin_known = false;
  expect(ev(EventType::HwRun), "W2", MS::SEARCH);
  q.bin_known = true;
  expect(search(), "S2", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
}

TEST_F(MissionSM, S3_unclear_look_closer_then_S4_skip)
{
  to_search();
  for (int i = 0; i < 2; ++i) {
    expect(search(FaultCode::F11_CLASS_UNCLEAR, 5), "S3", MS::PATH_PLANNING);
    EXPECT_TRUE(sm.context().task.reobserve);
    expect(plan(true), "P1", MS::PATH_TRACKING);
    expect(track(TrackOutcome::Arrived), "K1", MS::SEARCH);
  }
  expect(search(FaultCode::F11_CLASS_UNCLEAR, 5), "S5", MS::PATH_PLANNING);  // S4 then nothing usable
  EXPECT_TRUE(q.unreachable.count(5));
}

TEST_F(MissionSM, S5_nothing_found_next_viewpoint)
{
  to_search();
  expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::SearchViewpoint);
  EXPECT_EQ(sm.context().viewpoint_index, 1u);
}

TEST_F(MissionSM, S6_no_viewpoint_left_done)
{
  q.viewpoints = 0;
  to_search();
  expect(search(FaultCode::F10_NOTHING_FOUND), "S6", MS::DONE);
}

TEST_F(MissionSM, S7_camera_pose_invalid)
{
  to_search();
  expect(search(FaultCode::F12_CAMERA_POSE_INVALID), "S7", MS::FAULT);
  EXPECT_EQ(sm.context().fault_count, 1);
}

TEST_F(MissionSM, S8_timeout)
{
  to_search();
  expect(ev(EventType::Timeout, Module::Search), "S8", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F12_CAMERA_POSE_INVALID);
}

TEST_F(MissionSM, S9_error_is_F90)
{
  to_search();
  expect(ev(EventType::Error, Module::Search), "S9", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F90_MODULE_ERROR);
}

TEST_F(MissionSM, S10_hardware_code_kept_and_not_recovered)
{
  to_search();
  expect(search(FaultCode::H03_CAMERA_NO_FRAMES), "S10", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::H03_CAMERA_NO_FRAMES);
  auto r = ev(EventType::RecoveryResult, Module::Recovery);
  r.success = true;
  expect(r, "R2", MS::FAULT);
  EXPECT_FALSE(sm.context().recoverable);
}

TEST_F(MissionSM, stale_result_is_dropped)
{
  to_search();
  auto e = search();
  e.request_id = sm.context().request_id + 1;
  EXPECT_FALSE(sm.handle(e).has_value());
  EXPECT_EQ(sm.state(), MS::SEARCH);
}

// ---- PATH_PLANNING ----

TEST_F(MissionSM, P1_path) {to_tracking_object();}

TEST_F(MissionSM, P2_then_P3_object_unreachable)
{
  to_planning_object();
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P2", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.attempt, 2);
  q.pickable = false;
  expect(plan(false), "P3", MS::SEARCH);
  EXPECT_TRUE(q.unreachable.count(7));
}

TEST_F(MissionSM, P2_footprint_collision_counts_as_failure)
{
  to_planning_object();
  auto e = plan(true);
  e.footprint_ok = false;
  expect(e, "P2", MS::PATH_PLANNING);
}

TEST_F(MissionSM, P4_viewpoint_unreachable_skipped)
{
  to_search();
  expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
  expect(plan(false), "P4", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().viewpoint_index, 2u);
  expect(plan(false), "P4", MS::DONE);
}

TEST_F(MissionSM, P5_no_path_to_bin)
{
  to_retreat_holding();
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P5", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F40_NO_PATH);
}

TEST_F(MissionSM, R1_after_P5_tries_every_approach_again)
{
  to_retreat_holding();
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P5", MS::FAULT);   // all three approach directions used
  expect(recovery(true), "R1", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
  EXPECT_EQ(sm.context().task.attempt, 0);   // was 2: the next plan failure went straight to P5 again
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
}

TEST_F(MissionSM, P6_start_occupied_unstick_once)
{
  to_planning_object();
  expect(plan(false, kNav2StartOccupied), "P6", MS::PATH_PLANNING);
  EXPECT_TRUE(sm.context().unstick);
  EXPECT_EQ(sm.context().task.attempt, 0);
  expect(plan(false, kNav2StartOccupied), "P2", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  EXPECT_FALSE(sm.context().unstick);
}

TEST_F(MissionSM, P7_timeout_like_no_path)
{
  to_planning_object();
  expect(ev(EventType::Timeout, Module::Plan), "P7", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.attempt, 1);
}

TEST_F(MissionSM, P8_error)
{
  to_planning_object();
  expect(ev(EventType::Error, Module::Plan), "P8", MS::FAULT);
}

// ---- PATH_TRACKING ----

TEST_F(MissionSM, K2_to_pick) {to_pick();}

TEST_F(MissionSM, K3_to_place) {to_place();}

TEST_F(MissionSM, K4_viewpoint_to_search)
{
  to_search();
  expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K4", MS::SEARCH);
}

TEST_F(MissionSM, C7_picked_bin_unknown_bin_search)
{
  to_pick();
  q.bin_known = false;
  expect(pick_exec(true), "C7", MS::SEARCH);
  EXPECT_TRUE(sm.context().search_bins);
}

TEST_F(MissionSM, K6_K7_K8_replan_and_K9_exhausted)
{
  to_tracking_object();
  auto t = sm.handle(ev(EventType::TrackStuck, Module::Track));
  ASSERT_TRUE(t);
  EXPECT_EQ(t->row, "K6");
  EXPECT_TRUE(t->cancel_requests);
  EXPECT_TRUE(sm.context().unstick);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Nav2Failed), "K7", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(ev(EventType::Timeout, Module::Track), "K9", MS::FAULT);  // replans used up (2)
  EXPECT_EQ(sm.context().fault.code, FaultCode::F41_TRACKING_FAILED);
}

TEST_F(MissionSM, K8_timeout_replans)
{
  to_tracking_object();
  expect(ev(EventType::Timeout, Module::Track), "K8", MS::PATH_PLANNING);
}

TEST_F(MissionSM, K11_error)
{
  to_tracking_object();
  expect(ev(EventType::Error, Module::Track), "K11", MS::FAULT);
}

TEST_F(MissionSM, replans_survive_replanning_of_the_same_task)
{
  to_fault_f41();  // would loop forever if P1 reset the counter
  EXPECT_EQ(sm.context().fault.code, FaultCode::F41_TRACKING_FAILED);
}

// ---- PICK ----

TEST_F(MissionSM, C1_out_of_reach_then_C2)
{
  to_pick();
  for (int i = 0; i < 2; ++i) {
    expect(pick_check(CheckReason::NotInReach), "C1", MS::PATH_PLANNING);
    expect(plan(true), "P1", MS::PATH_TRACKING);
    expect(track(TrackOutcome::Arrived), "K2", MS::PICK);
  }
  expect(pick_check(CheckReason::NotInReach), "C2", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.attempt, 1);
  EXPECT_TRUE(q.lost.empty());   // checks before the grasp do not move the object: coverage kept
}

TEST_F(MissionSM, C3_not_found)
{
  to_pick();
  expect(pick_check(CheckReason::NotFound), "C3", MS::SEARCH);
  EXPECT_TRUE(q.detected.count(7));
  EXPECT_EQ(q.lost, (LostList{{7, LostCause::PickNotFound}}));
}

TEST_F(MissionSM, C13_camera_could_not_check_is_F12_object_kept)
{
  to_pick();
  auto e = pick_check(CheckReason::NoView);
  e.detail = "no floor plane";
  expect(e, "C13", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F12_CAMERA_POSE_INVALID);
  EXPECT_FALSE(q.detected.count(7));   // not lost: its position stays
  EXPECT_TRUE(q.lost.empty());
}

TEST_F(MissionSM, C4_then_C5_cannot_grasp)
{
  to_pick();
  expect(pick_check(CheckReason::CannotGrasp), "C4", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K2", MS::PICK);
  expect(pick_check(CheckReason::CannotGrasp), "C4", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K2", MS::PICK);
  q.pickable = false;
  expect(pick_check(CheckReason::CannotGrasp), "C5", MS::SEARCH);
  EXPECT_TRUE(q.unreachable.count(7));
  EXPECT_TRUE(q.lost.empty());
}

TEST_F(MissionSM, C6_class_unknown_look_again)
{
  to_pick();
  expect(pick_check(CheckReason::ClassUnknown), "C6", MS::PATH_PLANNING);
  EXPECT_TRUE(sm.context().task.reobserve);
  EXPECT_TRUE(q.lost.empty());
}

TEST_F(MissionSM, C7_picked_to_bin)
{
  to_retreat_holding();
  EXPECT_TRUE(sm.context().holding);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
  EXPECT_TRUE(q.picked.count(7));
  EXPECT_TRUE(q.lost.empty());
}

TEST_F(MissionSM, C7_success_wins_over_fault_code_D5)
{
  to_pick();
  expect(pick_exec(true, FaultCode::F21_GRASP_MISSED), "C7", MS::PATH_PLANNING);
}

TEST_F(MissionSM, C8_three_retries_then_C9)
{
  to_pick();
  for (int i = 0; i < 3; ++i) {
    expect(pick_exec(false, FaultCode::F21_GRASP_MISSED), "C8", MS::PICK);
  }
  expect(pick_exec(false, FaultCode::F21_GRASP_MISSED), "C9", MS::SEARCH);
  EXPECT_TRUE(q.unreachable.count(7));
  // A missed grasp may nudge it, but every retry looks again first (C3 if it moved too far); C9 gives it up.
  EXPECT_TRUE(q.lost.empty());
}

TEST_F(MissionSM, C10_hardware_code)
{
  to_pick();
  expect(pick_exec(false, FaultCode::H01_MOTOR_NO_RESPONSE), "C10", MS::FAULT);
}

TEST_F(MissionSM, C11_timeout_is_F90_D6)
{
  to_pick();
  expect(ev(EventType::Timeout, Module::Pick), "C11", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F90_MODULE_ERROR);
}

TEST_F(MissionSM, C12_failure_without_code_is_F90_D4)
{
  to_pick();
  expect(pick_exec(false, ""), "C12", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F90_MODULE_ERROR);
}

// ---- PLACE ----

TEST_F(MissionSM, L1_detected_bin_not_seen)
{
  to_place();
  auto e = ev(EventType::PlaceResult, Module::Place);
  e.stage = CheckStage::Check;
  e.reason = CheckReason::BinNotSeen;
  expect(e, "L1", MS::SEARCH);
  EXPECT_TRUE(q.forgotten.count(1));
  EXPECT_TRUE(sm.context().search_bins);
  EXPECT_TRUE(q.lost.empty());   // still held
}

TEST_F(MissionSM, L2_configured_bin_wrong)
{
  q.from_config = true;
  to_place();
  auto e = ev(EventType::PlaceResult, Module::Place);
  e.stage = CheckStage::Check;
  e.reason = CheckReason::ClassMismatch;
  expect(e, "L2", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F30_CANNOT_PLACE);
  EXPECT_TRUE(q.lost.empty());
}

TEST_F(MissionSM, L10_tag_bin_not_confirmed_reads_its_tag_once_more_then_F30)
{
  q.from_config = true;
  q.tag_bins = true;
  to_place();
  auto e = ev(EventType::PlaceResult, Module::Place);
  e.stage = CheckStage::Check;
  e.reason = CheckReason::ClassMismatch;
  expect(e, "L10", MS::PATH_PLANNING);
  EXPECT_TRUE(q.rechecked.count(1));
  EXPECT_EQ(sm.context().task.kind, TaskKind::SearchViewpoint);
  EXPECT_EQ(sm.context().task.target_id, kBinCheck);
  EXPECT_TRUE(sm.context().bin_view_wide);
  EXPECT_TRUE(sm.context().holding);
  q.bins_ok = false;   // the tag is not read there either
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K4", MS::SEARCH);
  expect(search(), "S14", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F30_CANNOT_PLACE);
}

TEST_F(MissionSM, L11_executor_F30_next_direction_once_then_L12)
{
  to_place();
  expect(place_exec(false, FaultCode::F30_CANNOT_PLACE), "L11", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
  EXPECT_EQ(sm.context().task.attempt, 1);
  EXPECT_TRUE(sm.context().holding);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K3", MS::PLACE);
  expect(place_exec(false, FaultCode::F30_CANNOT_PLACE), "L12", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F30_CANNOT_PLACE);
  expect(recovery(true), "R2", MS::FAULT);   // no recovery after F30
  EXPECT_FALSE(sm.context().recoverable);
}

TEST_F(MissionSM, L3_placed_next)
{
  to_place();
  auto t = sm.handle(place_exec(true));
  ASSERT_TRUE(t);
  EXPECT_EQ(t->row, "L3");
  EXPECT_NE(sm.state(), MS::PATH_TRACKING);   // no retreat
  EXPECT_EQ(sm.context().objects_placed, 1);
  EXPECT_FALSE(sm.context().holding);
  EXPECT_TRUE(q.placed.count(7));
  EXPECT_TRUE(q.lost.empty());
}

TEST_F(MissionSM, L4_last_object_then_done)
{
  sm.context().objects_placed = 2;
  to_place();
  expect(place_exec(true), "L4", MS::DONE);
  EXPECT_TRUE(q.lost.empty());
}

TEST_F(MissionSM, L5_fell_outside)
{
  to_place();
  expect(place_exec(false, FaultCode::F31_PLACE_MISSED), "L5", MS::SEARCH);
  EXPECT_TRUE(q.detected.count(7));
  EXPECT_EQ(q.lost, (LostList{{7, LostCause::PlaceMissed}}));
}

TEST_F(MissionSM, L6_dropped_before_bin)
{
  to_place();
  expect(place_exec(false, FaultCode::F22_DROPPED), "L6", MS::FAULT);
  EXPECT_EQ(q.lost, (LostList{{7, LostCause::DroppedAtPlace}}));
}

TEST_F(MissionSM, L7_L8_L9)
{
  to_place();
  expect(place_exec(false, FaultCode::H02_MOTOR_OVERLOAD), "L7", MS::FAULT);
  sm.handle(ev(EventType::MissionReset));
  to_place();
  expect(ev(EventType::Timeout, Module::Place), "L8", MS::FAULT);
  sm.handle(ev(EventType::MissionReset));
  to_place();
  expect(ev(EventType::Error, Module::Place), "L9", MS::FAULT);
  EXPECT_TRUE(q.lost.empty());   // not known whether it is still held: no guess where it lies
}

// ---- FAULT ----

TEST_F(MissionSM, R1_recovered_search)
{
  to_fault_f41();
  expect(recovery(true), "R1", MS::SEARCH);
}

TEST_F(MissionSM, R1_recovered_holding_goes_to_bin)
{
  to_retreat_holding();
  expect(ev(EventType::Error, Module::Plan), "P8", MS::FAULT);
  expect(recovery(true), "R1", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
}

TEST_F(MissionSM, R2_hardware_code_not_recoverable)
{
  to_pick();
  expect(pick_exec(false, FaultCode::H01_MOTOR_NO_RESPONSE), "C10", MS::FAULT);
  auto t = sm.handle(recovery(true));
  ASSERT_TRUE(t);
  EXPECT_EQ(t->row, "R2");
  EXPECT_FALSE(t->run_entry);
  EXPECT_FALSE(sm.context().recoverable);
}

TEST_F(MissionSM, R2_fault_budget)
{
  for (int i = 0; i < 3; ++i) {
    if (i == 0) {
      to_search();
    }
    expect(search(FaultCode::F12_CAMERA_POSE_INVALID), "S7", MS::FAULT);
    expect(recovery(true), "R1", MS::SEARCH);
  }
  expect(search(FaultCode::F12_CAMERA_POSE_INVALID), "S7", MS::FAULT);
  expect(recovery(true), "R2", MS::FAULT);
}

TEST_F(MissionSM, R3_R4_recovery_failed)
{
  to_fault_f41();
  expect(recovery(false), "R3", MS::FAULT);
  EXPECT_FALSE(sm.context().recoverable);
  sm.handle(ev(EventType::MissionReset));
  to_fault_f41();
  expect(ev(EventType::Timeout, Module::Recovery), "R4", MS::FAULT);
}

// ---- DONE and a full run ----

TEST_F(MissionSM, D8_done_ignores_hardware_until_reset)
{
  q.viewpoints = 0;
  to_search();
  expect(search(FaultCode::F10_NOTHING_FOUND), "S6", MS::DONE);
  EXPECT_FALSE(sm.handle(ev(EventType::HwNotRun)).has_value());
  EXPECT_FALSE(sm.handle(ev(EventType::HwRun)).has_value());
  expect(ev(EventType::MissionReset), "G3", MS::WAIT);
}

TEST_F(MissionSM, full_run_three_objects)
{
  to_search();
  q.pickable = true;
  for (int n = 1; n <= 3; ++n) {
    q.next_id = 10 + n;
    expect(search(), "S1", MS::PATH_PLANNING);
    expect(plan(true), "P1", MS::PATH_TRACKING);
    expect(track(TrackOutcome::Arrived), "K2", MS::PICK);
    expect(pick_exec(true), "C7", MS::PATH_PLANNING);
    expect(plan(true), "P1", MS::PATH_TRACKING);
    expect(track(TrackOutcome::Arrived), "K3", MS::PLACE);
    if (n < 3) {
      q.pickable = false;
      expect(place_exec(true), "L3", MS::SEARCH);
      q.pickable = true;
    } else {
      expect(place_exec(true), "L4", MS::DONE);
    }
  }
  EXPECT_EQ(sm.context().objects_placed, 3);
  EXPECT_EQ(q.placed.size(), 3u);
  EXPECT_EQ(sm.context().fault_count, 0);
}

// ---- mission flow (docs/mission-flow.md): route to the bins, deliver, explore, return ----

class MissionFlow : public MissionSM
{
protected:
  void SetUp() override
  {
    q.bins_ok = false;   // materials come from the AprilTags at the last route viewpoint
    q.viewpoints = 3;    // viewpoint 2 looks at the bins
    q.home = true;
  }
  uint8_t phase() const {return static_cast<uint8_t>(sm.context().phase);}
  // Drive to the next viewpoint and scan there.
  void drive_and_scan(const std::string & plan_row = "P1")
  {
    expect(plan(true), plan_row, MS::PATH_TRACKING);
    expect(track(TrackOutcome::Arrived), "K4", MS::SEARCH);
  }
};

TEST_F(MissionFlow, W3_remembers_home_once)
{
  to_search();
  EXPECT_EQ(q.remembered, 1);
  sm.handle(ev(EventType::HwNotRun));
  expect(ev(EventType::HwRun), "W3", MS::SEARCH);
  EXPECT_EQ(q.remembered, 1);
  EXPECT_EQ(phase(), MS::PHASE_ROUTE);
}

TEST_F(MissionFlow, S11_route_records_objects_and_drives_on)
{
  to_search();
  q.pickable = true;  // seen, but not every class yet: keep driving toward the bins
  expect(search(), "S11", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::SearchViewpoint);
  EXPECT_EQ(sm.context().task.target_id, 0);
  drive_and_scan();
  expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.target_id, 1);
  EXPECT_EQ(phase(), MS::PHASE_ROUTE);
}

// Tags first (2026-12-09): even with every class seen and one on the way, the route phase does not pick.
TEST_F(MissionFlow, route_phase_does_not_pick_until_the_tags_are_read)
{
  to_search();
  q.pickable = true;
  q.all_found = true;
  q.on_route = true;
  expect(search(), "S11", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::SearchViewpoint);
  EXPECT_EQ(phase(), MS::PHASE_ROUTE);
  drive_and_scan();
  q.bins_ok = true;  // all three tags read: deliver what was recorded
  expect(search(), "S1", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Object);
  EXPECT_EQ(phase(), MS::PHASE_DELIVER);
}

TEST_F(MissionFlow, S13_holding_in_route_goes_from_bin_front_to_bin_front)
{
  q.gripper = true;  // resumed holding an object (W2) before the tags were read
  q.bin_known = false;
  expect(ev(EventType::HwRun), "W2", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.target_id, kBinCheck);
  drive_and_scan();
  expect(search(), "S13", MS::PATH_PLANNING);   // that tag did not give the held object's bin: the next bin front
  drive_and_scan();
  q.bin_known = true;                           // read
  expect(search(), "S2", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
}

// K15 (user 2026-12-13): the tag of the bin being driven to was read on the way: stop and go on, no look there.
TEST_F(MissionFlow, K15_bin_tag_read_on_the_way_stops_and_goes_to_the_next_bin_front)
{
  q.gripper = true;
  q.bin_known = false;
  expect(ev(EventType::HwRun), "W2", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.target_id, kBinCheck);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  q.read_bins.insert(0);
  auto t = sm.handle(track(TrackOutcome::TargetSeen));
  ASSERT_TRUE(t.has_value());
  EXPECT_TRUE(t->cancel_requests);   // the drive is stopped
  EXPECT_EQ(t->row, "S13");          // still holding with its bin unknown: the next bin front
  EXPECT_EQ(sm.state(), MS::PATH_PLANNING);
  ASSERT_EQ(q.checked.size(), 1u);
  EXPECT_EQ(q.checked[0], 0);
}

TEST_F(MissionFlow, K15_bin_tag_read_on_the_way_with_the_held_bin_known_goes_to_that_bin)
{
  q.gripper = true;
  q.bin_known = false;
  expect(ev(EventType::HwRun), "W2", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  q.read_bins.insert(0);
  q.bin_known = true;
  auto t = sm.handle(track(TrackOutcome::Arrived));   // read just before arriving: no look either
  ASSERT_TRUE(t.has_value());
  EXPECT_EQ(sm.state(), MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
}

TEST_F(MissionFlow, K4_bin_front_unread_still_looks)
{
  q.gripper = true;
  q.bin_known = false;
  expect(ev(EventType::HwRun), "W2", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K4", MS::SEARCH);
  EXPECT_FALSE(sm.handle(track(TrackOutcome::TargetSeen)).has_value());   // ignored outside tracking
}

// F10 at a bin front (the tag-only scan sees no objects) while holding: the held object still has to go somewhere.
TEST_F(MissionFlow, S2_after_empty_bin_front_scan_when_the_tags_are_read)
{
  q.gripper = true;  // holding, bins unread (as after P9 -> C7)
  q.bin_known = false;
  expect(ev(EventType::HwRun), "W2", MS::PATH_PLANNING);
  drive_and_scan();
  q.bins_ok = true;  // the tags were read on the way in, the scan itself saw nothing (simulated seed 5)
  q.bin_known = true;
  expect(search(FaultCode::F10_NOTHING_FOUND), "S2", MS::PATH_PLANNING);   // was E2: home holding it
  EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
  EXPECT_EQ(phase(), MS::PHASE_DELIVER);
}

TEST_F(MissionFlow, S13_after_empty_bin_front_scan_when_the_held_bin_is_unknown)
{
  q.gripper = true;
  q.bin_known = false;
  expect(ev(EventType::HwRun), "W2", MS::PATH_PLANNING);
  drive_and_scan();
  expect(search(FaultCode::F10_NOTHING_FOUND), "S13", MS::PATH_PLANNING);   // was S5: back along the route
  EXPECT_EQ(sm.context().task.target_id, kBinCheck);
}

TEST_F(MissionSM, S1_recorded_object_after_empty_scan_out_of_the_route)
{
  to_search();       // bins known from the start: deliver phase
  q.pickable = true;  // recorded earlier, nothing new in this scan
  expect(search(FaultCode::F10_NOTHING_FOUND), "S1", MS::PATH_PLANNING);   // was S5: next viewpoint
  EXPECT_EQ(sm.context().task.kind, TaskKind::Object);
}

TEST_F(MissionFlow, S14_tags_never_read_is_F30)
{
  to_search();
  for (int i = 0; i < 3; ++i) {
    expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
    drive_and_scan();
  }
  expect(search(FaultCode::F10_NOTHING_FOUND), "S6", MS::PATH_PLANNING);  // route used up: bin fronts
  EXPECT_EQ(sm.context().task.target_id, kBinCheck);
  for (int i = 1; i < sm.limits().bin_view_tries; ++i) {
    drive_and_scan();
    expect(search(), "S15", MS::PATH_PLANNING);
  }
  drive_and_scan();
  // F30 policy (b): one more look from farther with the full scan, then F30
  expect(search(), "S17", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.target_id, kBinCheck);
  EXPECT_TRUE(sm.context().bin_view_wide);
  EXPECT_EQ(q.bin_check_retries, 1);
  drive_and_scan();
  EXPECT_TRUE(sm.context().bin_view_wide);   // kept to the SEARCH entry (K4 keeps the task): full scan there
  expect(search(), "S14", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F30_CANNOT_PLACE);
  EXPECT_EQ(q.bin_check_retries, 1);
}

TEST_F(MissionFlow, no_route_goes_to_the_bins_first)
{
  q.viewpoints = 0;          // config/mission.yaml has no viewpoints until the maze is set
  to_search();
  q.pickable = true;
  expect(search(), "S15", MS::PATH_PLANNING);  // straight to a bin front, not home (E2)
  drive_and_scan();
  q.bins_ok = true;
  expect(search(), "S1", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Object);
}

TEST_F(MissionFlow, deliver_recorded_objects_after_tags)
{
  to_search();
  q.pickable = true;
  expect(search(), "S11", MS::PATH_PLANNING);
  drive_and_scan();
  expect(search(), "S11", MS::PATH_PLANNING);
  drive_and_scan();
  expect(search(), "S11", MS::PATH_PLANNING);
  drive_and_scan();
  expect(search(), "S15", MS::PATH_PLANNING);  // to a bin front
  drive_and_scan();
  q.bins_ok = true;
  expect(search(), "S1", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Object);
  EXPECT_EQ(phase(), MS::PHASE_DELIVER);
}

TEST_F(MissionFlow, E1_unreachable_frontier_skipped_then_home)
{
  q.viewpoints = 0;
  q.bins_ok = true;
  q.frontiers = 1;
  to_search();
  expect(search(FaultCode::F10_NOTHING_FOUND), "E1", MS::PATH_PLANNING);
  expect(plan(false), "E2", MS::PATH_PLANNING);
  EXPECT_EQ(q.skipped_frontiers, 1u);
  EXPECT_EQ(q.visited_frontiers, 0u);   // P4: unreachable
  EXPECT_EQ(sm.context().task.kind, TaskKind::Home);
  EXPECT_EQ(phase(), MS::PHASE_RETURN);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K13", MS::DONE);
}

TEST_F(MissionFlow, E1_object_found_while_exploring_is_delivered)
{
  q.viewpoints = 0;
  q.bins_ok = true;
  q.frontiers = 5;
  to_search();
  expect(search(FaultCode::F10_NOTHING_FOUND), "E1", MS::PATH_PLANNING);
  drive_and_scan();
  q.pickable = true;
  expect(search(), "S1", MS::PATH_PLANNING);
  EXPECT_EQ(phase(), MS::PHASE_DELIVER);
}

TEST_F(MissionFlow, E1_frontier_budget_then_home)
{
  q.viewpoints = 0;
  q.bins_ok = true;
  q.frontiers = 100;
  to_search();
  for (int i = 0; i < sm.limits().frontier_goals; ++i) {
    expect(search(FaultCode::F10_NOTHING_FOUND), "E1", MS::PATH_PLANNING);
    drive_and_scan();
  }
  expect(search(FaultCode::F10_NOTHING_FOUND), "E2", MS::PATH_PLANNING);
}

TEST_F(MissionFlow, E4_home_unreachable_is_done)
{
  q.viewpoints = 0;
  q.bins_ok = true;
  to_search();
  expect(search(FaultCode::F10_NOTHING_FOUND), "E2", MS::PATH_PLANNING);
  for (int i = 1; i < sm.limits().plan_attempts; ++i) {  // E5: rotate free and plan home again
    expect(plan(false), "E5", MS::PATH_PLANNING);
    EXPECT_TRUE(sm.context().unstick);
  }
  expect(plan(false), "E4", MS::DONE);
}

TEST_F(MissionFlow, K12_last_object_goes_home)
{
  q.bins_ok = true;  // straight to delivering
  to_search();
  q.pickable = true;
  for (int n = 1; n <= 3; ++n) {
    expect(search(), "S1", MS::PATH_PLANNING);
    expect(plan(true), "P1", MS::PATH_TRACKING);
    expect(track(TrackOutcome::Arrived), "K2", MS::PICK);
    expect(pick_exec(true), "C7", MS::PATH_PLANNING);
    expect(plan(true), "P1", MS::PATH_TRACKING);
    expect(track(TrackOutcome::Arrived), "K3", MS::PLACE);
    if (n < 3) {
      q.pickable = false;
      expect(place_exec(true), "L3", MS::SEARCH);
      q.pickable = true;
    } else {
      expect(place_exec(true), "K12", MS::PATH_PLANNING);
    }
  }
  EXPECT_EQ(sm.context().task.kind, TaskKind::Home);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K13", MS::DONE);
}

// ---- path re-check while driving (K14) ----

TEST_F(MissionSM, K14_path_blocked_replans_at_once_without_using_track_replans)
{
  to_tracking_object();
  for (int i = 0; i < sm.limits().blocked_replans; ++i) {
    auto t = sm.handle(track(TrackOutcome::PathBlocked));
    ASSERT_TRUE(t.has_value());
    EXPECT_EQ(t->row, "K14");
    EXPECT_TRUE(t->cancel_requests);
    EXPECT_EQ(sm.state(), MS::PATH_PLANNING);
    expect(plan(true), "P1", MS::PATH_TRACKING);
  }
  EXPECT_EQ(sm.context().task.replans, 0);
  // blocked budget used up: counts like a Nav2 failure (K7, then K9)
  expect(track(TrackOutcome::PathBlocked), "K7", MS::PATH_PLANNING);
}

TEST_F(MissionSM, K14_then_no_path_to_a_viewpoint_skips_it)
{
  to_search();
  expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::PathBlocked), "K14", MS::PATH_PLANNING);
  expect(plan(false), "P4", MS::PATH_PLANNING);  // next viewpoint, no fault
  EXPECT_EQ(sm.context().task.target_id, 1);
}

TEST_F(MissionSM, K14_then_no_path_to_an_object_tries_another_direction)
{
  to_tracking_object();
  expect(track(TrackOutcome::PathBlocked), "K14", MS::PATH_PLANNING);
  expect(plan(false), "P2", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.attempt, 1);
}

// ---- swap while carrying (X1-X3) ----

// P11: all approach directions failed: back out further along the way in, then one more round (2026-12-11).
class BackFurther : public MissionSM
{
protected:
  static MissionLimits with_back_further()
  {
    auto l = table_limits();
    l.back_further = 1;
    return l;
  }
  BackFurther()
  : MissionSM(with_back_further()) {}
};

TEST_F(BackFurther, bin_backs_out_once_then_F40)
{
  to_retreat_holding();
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P11", MS::PATH_PLANNING);
  EXPECT_TRUE(sm.context().back_further);
  EXPECT_EQ(sm.context().task.attempt, 0);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
  sm.context().back_further = false;   // planning_master takes it
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P5", MS::FAULT);   // once per task
  EXPECT_EQ(sm.context().fault.code, FaultCode::F40_NO_PATH);
}

TEST_F(BackFurther, bin_path_found_after_backing_out)
{
  to_retreat_holding();
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P11", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
}

TEST_F(BackFurther, object_backs_out_once_then_unreachable)
{
  to_planning_object();
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P11", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Object);
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P2", MS::PATH_PLANNING);
  q.pickable = false;
  expect(plan(false), "P3", MS::SEARCH);
  EXPECT_TRUE(q.unreachable.count(7));
}

class Swap : public MissionSM
{
protected:
  // Holding object 7, no path to the bin in any approach direction.
  void to_bin_without_path()
  {
    to_retreat_holding();
    expect(plan(false), "P2", MS::PATH_PLANNING);
    expect(plan(false), "P2", MS::PATH_PLANNING);
  }
};

TEST_F(Swap, X1_X2_X3_put_down_behind_and_carry_the_blocker)
{
  q.blocker = 9;
  to_bin_without_path();
  expect(plan(false), "X1", MS::PLACE);
  EXPECT_TRUE(sm.context().dropping);
  expect(place_exec(true), "X2", MS::PATH_TRACKING);
  EXPECT_TRUE(q.dropped.count(7));
  EXPECT_FALSE(q.placed.count(7));
  EXPECT_FALSE(sm.context().holding);
  EXPECT_EQ(sm.context().objects_placed, 0);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Retreat);
  expect(track(TrackOutcome::Arrived), "X3", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Object);
  EXPECT_EQ(sm.context().task.target_id, 9);
  EXPECT_FALSE(sm.context().dropping);
}

TEST_F(Swap, no_blocker_is_still_F40)
{
  to_bin_without_path();
  expect(plan(false), "P5", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F40_NO_PATH);
}

TEST_F(Swap, swap_budget_used_up_is_F42)
{
  q.blocker = 9;
  sm.context().swaps = sm.limits().swaps;
  to_bin_without_path();
  expect(plan(false), "P10", MS::FAULT);  // the blocker is still there and cannot be swapped any more
  EXPECT_EQ(sm.context().fault.code, FaultCode::F42_ROUTE_BLOCKED);
}

TEST_F(Swap, failed_put_down_is_not_a_place)
{
  q.blocker = 9;
  to_bin_without_path();
  expect(plan(false), "X1", MS::PLACE);
  expect(place_exec(false, FaultCode::F22_DROPPED), "L6", MS::FAULT);
  EXPECT_FALSE(sm.context().dropping);
  EXPECT_EQ(sm.context().swap_target, -1);
  EXPECT_EQ(sm.context().objects_placed, 0);
  EXPECT_EQ(q.lost, (LostList{{7, LostCause::PutDownFailed}}));   // near the put-down point, not at a bin
}

TEST_F(Swap, hardware_leaving_run_during_put_down_clears_it)
{
  q.blocker = 9;
  to_bin_without_path();
  expect(plan(false), "X1", MS::PLACE);
  expect(ev(EventType::HwNotRun), "G1", MS::WAIT);
  q.gripper = true;
  expect(ev(EventType::HwRun), "W2", MS::PATH_PLANNING);
  EXPECT_FALSE(sm.context().dropping);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
}

// ---- room to turn: put the held object down behind (X4, X5; turn_clearance.hpp) ----

class TurnRoom : public MissionSM
{
protected:
  // planning_master's answer instead of a plan: an object lies within the turning circle, no room ahead.
  Event put_down()
  {
    auto e = plan(false);
    e.put_down = true;
    e.detail = "object 9 lies 0.25 m away, within the turning circle, no room ahead";
    return e;
  }
  // Holding object 7 on the way to its bin.
  void to_bin_planning()
  {
    to_retreat_holding();
    ASSERT_EQ(sm.context().task.kind, TaskKind::Bin);
  }
};

TEST_F(TurnRoom, X4_X5_put_down_behind_then_the_next_task)
{
  to_bin_planning();
  EXPECT_TRUE(sm.may_put_down_to_turn());
  expect(put_down(), "X4", MS::PLACE);
  EXPECT_TRUE(sm.context().dropping);
  EXPECT_EQ(sm.context().swap_target, -1);
  EXPECT_EQ(sm.context().swaps, 0);            // not a swap: the swap budget stays
  EXPECT_FALSE(sm.may_put_down_to_turn());     // dropping now
  expect(place_exec(true), "X5", MS::PATH_TRACKING);
  EXPECT_TRUE(q.dropped.count(7));
  EXPECT_FALSE(q.placed.count(7));
  EXPECT_FALSE(sm.context().holding);
  EXPECT_EQ(sm.context().objects_placed, 0);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Retreat);
  EXPECT_EQ(sm.context().after_retreat, AfterRetreat::Next);
  // Backed away from it: the next task as after any retreat (the object put down is pickable again).
  expect(track(TrackOutcome::Arrived), "K5", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Object);
  EXPECT_EQ(sm.context().task.target_id, 7);
  EXPECT_TRUE(q.lost.empty());   // put down where planned: position known, coverage kept
}

TEST_F(TurnRoom, X4_once_per_object)
{
  to_bin_planning();
  expect(put_down(), "X4", MS::PLACE);
  expect(place_exec(true), "X5", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K5", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K2", MS::PICK);
  expect(pick_exec(true), "C7", MS::PATH_PLANNING);   // object 7 again
  EXPECT_FALSE(sm.may_put_down_to_turn());
  EXPECT_FALSE(sm.handle(put_down()).has_value());   // not again: planning_master backs up or plans instead
  EXPECT_EQ(sm.state(), MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
}

TEST_F(TurnRoom, put_down_ignored_when_empty_handed)
{
  to_planning_object();
  EXPECT_FALSE(sm.may_put_down_to_turn());
  EXPECT_FALSE(sm.handle(put_down()).has_value());
  EXPECT_EQ(sm.state(), MS::PATH_PLANNING);
}

TEST_F(TurnRoom, failed_put_down_is_a_place_failure)
{
  to_bin_planning();
  expect(put_down(), "X4", MS::PLACE);
  expect(place_exec(false, FaultCode::F22_DROPPED), "L6", MS::FAULT);
  EXPECT_FALSE(sm.context().dropping);
  EXPECT_FALSE(sm.context().holding);
  EXPECT_EQ(sm.context().objects_placed, 0);
  EXPECT_EQ(q.lost, (LostList{{7, LostCause::PutDownFailed}}));
}

TEST_F(TurnRoom, put_down_that_falls_over_is_searched_near_the_put_down_point)
{
  to_bin_planning();
  expect(put_down(), "X4", MS::PLACE);
  expect(place_exec(false, FaultCode::F31_PLACE_MISSED), "L5", MS::SEARCH);
  EXPECT_TRUE(q.detected.count(7));
  EXPECT_EQ(q.lost, (LostList{{7, LostCause::PutDownFailed}}));
}

TEST_F(Swap, X1_swap_still_ends_with_X2_X3)
{
  q.blocker = 9;
  to_bin_without_path();
  expect(plan(false), "X1", MS::PLACE);
  expect(place_exec(true), "X2", MS::PATH_TRACKING);
  EXPECT_EQ(sm.context().after_retreat, AfterRetreat::Blocker);
  EXPECT_TRUE(sm.context().turn_drops.empty());   // a swap is not counted as a put-down for turning
  EXPECT_TRUE(q.lost.empty());
}

TEST_F(MissionFlow, E1_unreachable_frontiers_use_their_own_budget)
{
  q.viewpoints = 0;
  q.bins_ok = true;
  q.frontiers = 200;
  to_search();
  expect(search(FaultCode::F10_NOTHING_FOUND), "E1", MS::PATH_PLANNING);
  for (int i = 1; i < sm.limits().frontier_skips; ++i) {
    expect(plan(false), "E1", MS::PATH_PLANNING);
  }
  EXPECT_EQ(sm.context().frontier_goals, 1);  // only the frontier now being planned counts as a drive
  expect(plan(false), "E2", MS::PATH_PLANNING);
}

// ---- a recorded object blocks the way while empty-handed (P9) ----

TEST_F(MissionFlow, P9_route_viewpoint_blocked_by_an_object_picks_it)
{
  to_search();
  q.pickable = true;
  expect(search(), "S11", MS::PATH_PLANNING);
  q.blocker = 0;  // same number as the viewpoint index (0): still an object id, not the viewpoint
  expect(plan(false), "P9", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Object);
  EXPECT_EQ(sm.context().task.target_id, 0);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K2", MS::PICK);
  q.bin_known = false;
  expect(pick_exec(true), "C7", MS::PATH_PLANNING);  // to a bin front (S13 rule)
  EXPECT_EQ(sm.context().task.target_id, kBinCheck);
}

TEST_F(MissionSM, P9_object_blocked_by_another_object_picks_that_one_first)
{
  to_planning_object();  // object 7
  q.blocker = 8;
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P2", MS::PATH_PLANNING);
  expect(plan(false), "P9", MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.target_id, 8);
}

TEST_F(MissionFlow, K4_visited_frontier_is_not_offered_again)
{
  q.viewpoints = 0;
  q.bins_ok = true;
  q.frontiers = 3;
  to_search();
  expect(search(FaultCode::F10_NOTHING_FOUND), "E1", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K4", MS::SEARCH);
  EXPECT_EQ(q.skipped_frontiers, 1u);
  EXPECT_EQ(q.visited_frontiers, 1u);         // K4: kept apart from unreachable ones (forget_seen clears it)
  EXPECT_EQ(sm.context().frontier_skips, 0);  // visited, not unreachable
}

// ---- route phase does not end before the bin tags are read ----

TEST_F(MissionFlow, S15_bin_fronts_unreachable_tried_then_F30)
{
  to_search();
  for (int i = 0; i < 2; ++i) {
    expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
    drive_and_scan();
  }
  expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);  // last route viewpoint
  // last viewpoint and then every bin front unreachable, no frontier: bin_view_tries drives, then F30
  for (int i = 0; i < sm.limits().bin_view_tries; ++i) {
    expect(plan(false), "P4", MS::PATH_PLANNING);
    EXPECT_EQ(sm.context().task.target_id, kBinCheck);
    EXPECT_EQ(phase(), MS::PHASE_ROUTE);
  }
  expect(plan(false), "S17", MS::PATH_PLANNING);   // F30 policy (b): once more from farther
  expect(plan(false), "S14", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F30_CANNOT_PLACE);
}

// p3_miss with every tag read (target_planner.infer_last_bin false, 2026-12-10): the last bin front was cut off by an
// object, the looks were used up, P9 carried the object away. The bin front then gets its looks again, no F30.
TEST_F(MissionFlow, placed_blocker_gives_the_bin_fronts_their_looks_again)
{
  to_search();
  for (int i = 0; i < 2; ++i) {
    expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
    drive_and_scan();
  }
  expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);  // last route viewpoint
  for (int i = 0; i < sm.limits().bin_view_tries; ++i) {
    expect(plan(false), "P4", MS::PATH_PLANNING);
  }
  expect(plan(false), "S17", MS::PATH_PLANNING);   // once more from farther
  q.blocker = 4;
  expect(plan(false), "P9", MS::PATH_PLANNING);    // that one is cut off too: carry the object away
  q.blocker = -1;
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K2", MS::PICK);
  q.bin_known = true;                              // its own bin was read already
  expect(pick_exec(true), "C7", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K3", MS::PLACE);
  const int retries = q.bin_check_retries;
  expect(place_exec(true), "L3", MS::SEARCH);         // the fixture scans at stops
  expect(search(), "S15", MS::PATH_PLANNING);          // was S14 F30: no look left
  EXPECT_EQ(sm.context().task.target_id, kBinCheck);
  EXPECT_EQ(sm.context().bin_view_tries, 1);
  EXPECT_EQ(sm.context().bin_view_retries, 0);
  EXPECT_EQ(q.bin_check_retries, retries + 1);
}

// User 2026-12-10: every tag is read while it can be; the last bin front out of reach: infer it and go on (S18).
TEST_F(MissionFlow, S18_last_bin_front_unreachable_infers_it_and_goes_on)
{
  to_search();
  for (int i = 0; i < 2; ++i) {
    expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
    drive_and_scan();
  }
  expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
  for (int i = 0; i < sm.limits().bin_view_tries; ++i) {
    expect(plan(false), "P4", MS::PATH_PLANNING);
  }
  expect(plan(false), "S17", MS::PATH_PLANNING);
  q.infer_ok = true;
  q.pickable = true;
  expect(plan(false), "S18", MS::PATH_PLANNING);   // was S14 F30
  EXPECT_EQ(sm.context().task.kind, TaskKind::Object);
  EXPECT_EQ(phase(), MS::PHASE_DELIVER);
}

TEST_F(MissionFlow, swap_on_the_way_to_a_bin_front_keeps_the_route_phase)
{
  q.gripper = true;
  q.bin_known = false;
  expect(ev(EventType::HwRun), "W2", MS::PATH_PLANNING);  // holding: to a bin front
  q.blocker = 9;
  expect(plan(false), "X1", MS::PLACE);
  expect(place_exec(true), "X2", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "X3", MS::PATH_PLANNING);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(track(TrackOutcome::Arrived), "K2", MS::PICK);
  expect(pick_exec(true), "C7", MS::PATH_PLANNING);  // to a bin front again, no F30
  EXPECT_EQ(sm.context().task.kind, TaskKind::SearchViewpoint);
  EXPECT_EQ(sm.context().task.target_id, kBinCheck);
  EXPECT_EQ(phase(), MS::PHASE_ROUTE);
}

// ---- F42: the way to the bins is blocked by an object that cannot be picked ----

TEST_F(Swap, P10_blocker_cannot_be_picked_is_F42_not_recovered)
{
  q.unpickable_blocker = 9;
  to_bin_without_path();
  expect(plan(false), "P10", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F42_ROUTE_BLOCKED);
  expect(recovery(true), "R2", MS::FAULT);
  EXPECT_FALSE(sm.context().recoverable);
}

TEST_F(MissionFlow, S16_bin_fronts_cut_off_by_an_unpickable_object_is_F42)
{
  q.unpickable_blocker = 9;
  to_search();
  for (int i = 0; i < 2; ++i) {
    expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
    drive_and_scan();
  }
  expect(search(FaultCode::F10_NOTHING_FOUND), "S5", MS::PATH_PLANNING);
  for (int i = 0; i < sm.limits().bin_view_tries; ++i) {
    expect(plan(false), "P4", MS::PATH_PLANNING);
  }
  expect(plan(false), "S16", MS::FAULT);
  EXPECT_EQ(sm.context().fault.code, FaultCode::F42_ROUTE_BLOCKED);
}

// ---- objects detected while driving: SEARCH only when an object was lost (scan_at_stops false) ----

class DriveDetect : public ::testing::Test
{
protected:
  FakeQueries q;
  static MissionLimits limits()
  {
    MissionLimits l;
    l.plan_attempts = 3;
    l.back_further = 0;
    l.scan_at_stops = false;
    return l;
  }
  MissionStateMachine sm{q, limits()};
  Event ev(EventType t, Module m = Module::None)
  {
    Event e;
    e.type = t;
    e.module = m;
    e.request_id = sm.context().request_id;
    return e;
  }
  void expect(const Event & e, const std::string & row, uint8_t state)
  {
    auto t = sm.handle(e);
    ASSERT_TRUE(t.has_value()) << "expected row " << row;
    EXPECT_EQ(t->row, row);
    EXPECT_EQ(sm.state(), state) << "row " << row << " led to " << mission_state_name(sm.state());
  }
  Event plan(bool found)
  {
    auto e = ev(EventType::PlanResult, Module::Plan);
    e.path_found = found;
    return e;
  }
  Event arrived()
  {
    auto e = ev(EventType::TrackResult, Module::Track);
    e.track = TrackOutcome::Arrived;
    return e;
  }
  Event done(EventType t, Module m)  // pick / place EXECUTE succeeded
  {
    auto e = ev(t, m);
    e.stage = CheckStage::Execute;
    e.success = true;
    return e;
  }
  // Start with the bins read and an object recorded, pick it (C7, no retreat since main #17) and drive to its bin.
  void to_place()
  {
    q.bins_ok = true;
    q.pickable = true;
    expect(ev(EventType::HwRun), "W3", MS::PATH_PLANNING);
    expect(plan(true), "P1", MS::PATH_TRACKING);
    expect(arrived(), "K2", MS::PICK);
    expect(done(EventType::PickResult, Module::Pick), "C7", MS::PATH_PLANNING);
    EXPECT_EQ(sm.context().task.kind, TaskKind::Bin);
    expect(plan(true), "P1", MS::PATH_TRACKING);
    expect(arrived(), "K3", MS::PLACE);
  }
  void SetUp() override
  {
    q.bins_ok = false;
    q.viewpoints = 2;
    q.home = true;
  }
};

TEST_F(DriveDetect, start_and_viewpoints_do_not_stop_to_scan)
{
  expect(ev(EventType::HwRun), "S11", MS::PATH_PLANNING);   // straight to the first viewpoint
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(arrived(), "S11", MS::PATH_PLANNING);              // arrived: next viewpoint, no SEARCH
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(arrived(), "S15", MS::PATH_PLANNING);              // route used up: bin front
  EXPECT_EQ(sm.context().task.target_id, kBinCheck);
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(arrived(), "K4", MS::SEARCH);                      // in front of a bin: one look for the tag
}

// user 2026-12-13: driving views cut objects at the image border; stop and scan at each frontier
TEST(DriveDetectFrontierScan, frontier_arrival_scans_only_with_scan_at_frontiers)
{
  for (const bool scan : {false, true}) {
    FakeQueries q;
    q.bins_ok = true;
    q.viewpoints = 0;
    q.frontiers = 3;
    MissionLimits l;
    l.plan_attempts = 3;
    l.back_further = 0;
    l.scan_at_stops = false;
    l.scan_at_frontiers = scan;
    MissionStateMachine sm{q, l};
    Event e;
    e.type = EventType::HwRun;
    ASSERT_TRUE(sm.handle(e).has_value());
    ASSERT_EQ(sm.state(), MS::PATH_PLANNING);
    ASSERT_EQ(sm.context().task.kind, TaskKind::SearchViewpoint);
    ASSERT_LT(sm.context().task.target_id, 0);   // a frontier
    Event p;
    p.type = EventType::PlanResult;
    p.module = Module::Plan;
    p.request_id = sm.context().request_id;
    p.path_found = true;
    p.footprint_ok = true;
    ASSERT_TRUE(sm.handle(p).has_value());
    Event a;
    a.type = EventType::TrackResult;
    a.module = Module::Track;
    a.request_id = sm.context().request_id;
    a.track = TrackOutcome::Arrived;
    const auto t = sm.handle(a);
    ASSERT_TRUE(t.has_value());
    EXPECT_EQ(t->row, scan ? "K4" : "E1") << "scan_at_frontiers " << scan;
    EXPECT_EQ(sm.state(), scan ? MS::SEARCH : MS::PATH_PLANNING) << "scan_at_frontiers " << scan;
  }
}

// user 2026-12-13: an object recorded on the way to a frontier is picked at once (K16)
TEST(DriveDetectFrontierScan, K16_object_recorded_on_the_way_to_a_frontier_is_picked)
{
  FakeQueries q;
  q.bins_ok = true;
  q.viewpoints = 0;
  q.frontiers = 3;
  MissionLimits l;
  l.plan_attempts = 3;
  l.back_further = 0;
  l.scan_at_stops = false;
  l.scan_at_frontiers = true;
  MissionStateMachine sm{q, l};
  Event e;
  e.type = EventType::HwRun;
  ASSERT_TRUE(sm.handle(e).has_value());
  Event p;
  p.type = EventType::PlanResult;
  p.module = Module::Plan;
  p.request_id = sm.context().request_id;
  p.path_found = true;
  p.footprint_ok = true;
  ASSERT_TRUE(sm.handle(p).has_value());
  ASSERT_EQ(sm.state(), MS::PATH_TRACKING);
  q.pickable = true;   // recorded on the way
  Event s;
  s.type = EventType::TrackResult;
  s.module = Module::Track;
  s.request_id = sm.context().request_id;
  s.track = TrackOutcome::TargetSeen;
  const auto t = sm.handle(s);
  ASSERT_TRUE(t.has_value());
  EXPECT_TRUE(t->cancel_requests);
  EXPECT_EQ(sm.state(), MS::PATH_PLANNING);
  EXPECT_EQ(sm.context().task.kind, TaskKind::Object);
}

TEST_F(DriveDetect, unclear_object_is_looked_at_from_closer)
{
  q.unclear = 4;
  expect(ev(EventType::HwRun), "S3", MS::PATH_PLANNING);
  EXPECT_TRUE(sm.context().task.reobserve);
}

TEST_F(DriveDetect, object_lost_at_pick_triggers_a_scan)
{
  q.bins_ok = true;
  q.pickable = true;
  expect(ev(EventType::HwRun), "W3", MS::PATH_PLANNING);   // W3 decides from the records
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(arrived(), "K2", MS::PICK);
  auto e = ev(EventType::PickResult, Module::Pick);
  e.stage = CheckStage::Check;
  e.reason = CheckReason::NotFound;
  expect(e, "C3", MS::SEARCH);                              // not where it was recorded: scan
}

TEST_F(DriveDetect, dropped_object_is_looked_for_after_recovery)
{
  q.bins_ok = true;
  q.pickable = true;
  expect(ev(EventType::HwRun), "W3", MS::PATH_PLANNING);   // W3 decides from the records
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(arrived(), "K2", MS::PICK);
  auto picked = ev(EventType::PickResult, Module::Pick);
  picked.stage = CheckStage::Execute;
  picked.success = true;
  expect(picked, "C7", MS::PATH_PLANNING);
  expect(ev(EventType::GripLost), "G2", MS::FAULT);
  auto recovered = ev(EventType::RecoveryResult, Module::Recovery);
  recovered.success = true;
  expect(recovered, "R1", MS::SEARCH);                      // where it fell, although scans at stops are off
}

TEST_F(DriveDetect, other_faults_recover_without_a_scan)
{
  q.bins_ok = true;
  q.pickable = true;
  expect(ev(EventType::HwRun), "W3", MS::PATH_PLANNING);   // W3 decides from the records
  expect(plan(true), "P1", MS::PATH_TRACKING);
  expect(arrived(), "K2", MS::PICK);
  auto e = ev(EventType::PickResult, Module::Pick);
  e.stage = CheckStage::Check;
  e.reason = CheckReason::NoView;
  expect(e, "C13", MS::FAULT);
  auto recovered = ev(EventType::RecoveryResult, Module::Recovery);
  recovered.success = true;
  expect(recovered, "R1", MS::PATH_PLANNING);               // R1 decides from the records: the same object again
  EXPECT_EQ(sm.context().task.target_id, 7);
}

// main #17 took the retreat out after placing: without scans at stops L3 / L4 decide from the records at once.
// decide() used to label that S1 / S2 (it dropped its row), so the dashboard never counted L3 and saw L4 only as K12.
TEST_F(DriveDetect, L3_placed_next_object_keeps_its_row)
{
  to_place();
  expect(done(EventType::PlaceResult, Module::Place), "L3", MS::PATH_PLANNING);   // the next object, no retreat
  EXPECT_EQ(sm.context().task.kind, TaskKind::Object);
  EXPECT_EQ(sm.context().objects_placed, 1);
  EXPECT_FALSE(sm.context().holding);
}

TEST_F(DriveDetect, L3_placed_nothing_left_on_record_goes_on_searching)
{
  to_place();
  q.pickable = false;
  expect(done(EventType::PlaceResult, Module::Place), "S5", MS::PATH_PLANNING);   // next viewpoint (S5, as before)
  EXPECT_EQ(sm.context().objects_placed, 1);
}

TEST_F(DriveDetect, L4_last_object_home_known_K12)
{
  sm.context().objects_placed = 2;
  to_place();
  expect(done(EventType::PlaceResult, Module::Place), "K12", MS::PATH_PLANNING);  // back to the start
  EXPECT_EQ(sm.context().task.kind, TaskKind::Home);
  EXPECT_EQ(sm.context().objects_placed, 3);
}

TEST_F(DriveDetect, L4_last_object_home_unknown_done)
{
  q.home = false;
  sm.context().objects_placed = 2;
  to_place();
  expect(done(EventType::PlaceResult, Module::Place), "L4", MS::DONE);
  EXPECT_EQ(sm.context().objects_placed, 3);
}
