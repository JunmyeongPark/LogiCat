#include "logicat_mission/state/mission_state_machine.hpp"

namespace logicat_mission
{

MissionStateMachine::MissionStateMachine(MissionQueries & queries, MissionLimits limits)
: q_(queries), limits_(limits)
{
}

// ---- helpers ------------------------------------------------------------------------------------------

std::optional<Transition> MissionStateMachine::go(
  uint8_t to, const std::string & row, const std::string & reason, bool cancel)
{
  Transition t;
  t.from = state_;
  t.to = to;
  t.row = row;
  t.reason = reason;
  t.cancel_requests = cancel;
  if (to == MissionState::FAULT && state_ != MissionState::FAULT) {
    ++ctx_.fault_count;  // FAULT entry (9.2.3)
  }
  state_ = to;
  return t;
}

std::optional<Transition> MissionStateMachine::fault(
  const std::string & code, const std::string & detail, const std::string & row, bool cancel)
{
  ctx_.fault = make_fault(code, detail);
  return go(MissionState::FAULT, row, code + " " + detail, cancel);
}

// attempt and replans restart only when the task itself changes (9.1).
void MissionStateMachine::set_task(const Task & t)
{
  ctx_.bin_view_wide = false;
  const bool same = t.kind == ctx_.task.kind && t.target_id == ctx_.task.target_id;
  Task next = t;
  if (same) {
    next.attempt = ctx_.task.attempt;
    next.replans = ctx_.task.replans;
    next.blocked = ctx_.task.blocked;
    next.start_occupied_retried = ctx_.task.start_occupied_retried;
    next.backed_further = ctx_.task.backed_further;
  } else {
    next.attempt = 0;
    next.replans = 0;
    next.blocked = 0;
    next.start_occupied_retried = false;
    next.backed_further = 0;
  }
  ctx_.task = next;
}

void MissionStateMachine::set_retreat(AfterRetreat after)
{
  Task t;
  t.kind = TaskKind::Retreat;
  t.target_id = ctx_.task.target_id;
  set_task(t);
  ctx_.after_retreat = after;
}

// Common rule: a BIN task whose bin is unknown becomes a SEARCH for bins.
std::optional<Transition> MissionStateMachine::to_bin_or_search(const std::string & row, const std::string & reason)
{
  update_phase();
  if (q_.knows_bin_for_held_object()) {
    set_task(q_.bin_task());
    ctx_.search_bins = false;
    if (ctx_.phase == Phase::Explore) {
      ctx_.phase = Phase::Deliver;
    }
    return go(MissionState::PATH_PLANNING, row, reason + ", to the bin");
  }
  if (ctx_.phase == Phase::Route || !limits_.scan_at_stops) {  // bin materials not read: read them in front of
    return to_bin_view(row, reason + ", bin material unknown");     // the bins
  }
  ctx_.search_bins = true;
  return go(MissionState::SEARCH, row, reason + ", bin unknown: search for bins");
}

// The row that decided without a scan (W3, K4, C9, R1, L3, P3, ...) labels an S1 / S2 outcome, as
// next_object_or_search does with scans at stops; S3 and S5 / S6 keep their own rows.
std::optional<Transition> MissionStateMachine::decide(const std::string & row)
{
  update_phase();
  if (!ctx_.holding && !q_.has_pickable_object()) {
    const int32_t u = q_.unclear_object();
    if (u >= 0) {
      return unclear_object(u, "S3");
    }
  }
  return usable_target_or_viewpoint(row);
}

std::optional<Transition> MissionStateMachine::next_object_or_search(
  const std::string & row, const std::string & reason)
{
  if (!limits_.scan_at_stops) {  // nothing to scan for here: decide from the records
    (void)reason;
    return decide(row);
  }
  update_phase();
  if (ctx_.phase != Phase::Route && q_.has_pickable_object()) {
    if (ctx_.phase == Phase::Explore) {
      ctx_.phase = Phase::Deliver;
    }
    set_task(q_.next_object_task());
    return go(MissionState::PATH_PLANNING, row, reason + ", next object");
  }
  return go(MissionState::SEARCH, row, reason + ", search");
}

std::optional<Transition> MissionStateMachine::next_viewpoint_or_done(
  const std::string & row, const std::string & reason)
{
  if (q_.viewpoints_left(ctx_.viewpoint_index)) {
    set_task(q_.viewpoint_task(ctx_.viewpoint_index));
    ++ctx_.viewpoint_index;
    return go(MissionState::PATH_PLANNING, row, reason + ", next viewpoint");
  }
  return explore_or_home(row, reason + ", no viewpoint left");
}

// Route -> Deliver once every bin has its material. Without a route (no viewpoints, as config/mission.yaml until the
// maze is set) the route phase goes straight to the bin fronts (S15) and reads the tags first: before 2026-12-11 it
// skipped to Deliver, found nothing to pick and went home (E2, 0 placed in the p3_random sim).
void MissionStateMachine::update_phase()
{
  if (ctx_.phase == Phase::Route && q_.bins_confirmed()) {
    ctx_.phase = Phase::Deliver;
  }
}

// S13 (and K5 / W2 / R1 in the route phase), S15: bin materials still unknown. A tag is read only from the front of
// its bin, facing it: drive to the front of the nearest bin not read yet and scan there (K4 -> SEARCH with bins).
// Two read tags give the third bin. After bin_view_tries drives: F42 if an object cuts the way (S16), else F30.
std::optional<Transition> MissionStateMachine::to_bin_view(const std::string & row, const std::string & reason)
{
  const Task check = q_.bin_check_task();
  if (check.target_id < 0 || ctx_.bin_view_tries >= limits_.bin_view_tries) {
    if (check.target_id >= 0) {  // S16: the bin front is cut off by an object the robot cannot pick
      const int32_t blocker = q_.blocking_object(check, true);
      if (blocker >= 0) {
        return fault(FaultCode::F42_ROUTE_BLOCKED,
          "object " + std::to_string(blocker) + " blocks the way to the bins", "S16", false);
      }
    }
    return bin_view_retry_or_f30("S14", "bin tags not read in front of the bins");  // S17, else S14
  }
  ++ctx_.bin_view_tries;
  ctx_.search_bins = true;
  set_task(check);
  return go(MissionState::PATH_PLANNING, row,
    reason + ", to the front of bin " + std::to_string(check.target_id - kBinCheck));
}

// F30 policy (b) (user, 2026-12-07): before stopping on unread bin tags, look at a bin front once more, from
// farther (target_planner.bin_check_retry_extra) and with the full scan (S17); still unread: F30 without recovery.
std::optional<Transition> MissionStateMachine::bin_view_retry_or_f30(const std::string & row, const std::string & reason)
{
  if (ctx_.bin_view_retries < limits_.bin_view_retries) {
    q_.retry_bin_checks();
    const Task check = q_.bin_check_task();
    if (check.target_id >= 0) {
      ++ctx_.bin_view_retries;
      ctx_.bin_view_tries = limits_.bin_view_tries;  // this one look only
      ctx_.search_bins = true;
      set_task(check);
      ctx_.bin_view_wide = true;
      return go(MissionState::PATH_PLANNING, "S17",
        reason + ", look at bin " + std::to_string(check.target_id - kBinCheck) + " once more from farther");
    }
  }
  // S18 (user 2026-12-10): two tags read, the last bin front out of reach: its material is the one left, go on.
  if (q_.infer_missing_bin()) {
    ctx_.bin_view_tries = 0;
    ctx_.bin_view_retries = 0;
    ctx_.bin_view_wide = false;
    ctx_.search_bins = false;
    return usable_target_or_viewpoint("S18");
  }
  return fault(FaultCode::F30_CANNOT_PLACE, reason, row, false);
}

// E1 / E2: no viewpoint left. Explore a frontier while objects are missing, else go home, else DONE.
// No frontier in the route phase (user 2026-12-11): from the start the robot goes to the bin fronts first.
std::optional<Transition> MissionStateMachine::explore_or_home(const std::string & row, const std::string & reason)
{
  update_phase();
  if (ctx_.phase != Phase::Route && !ctx_.holding && ctx_.objects_placed < ctx_.objects_goal &&
    ctx_.frontier_goals < limits_.frontier_goals && ctx_.frontier_skips < limits_.frontier_skips &&
    q_.frontier_left())
  {
    ++ctx_.frontier_goals;
    set_task(q_.frontier_task());
    ctx_.phase = Phase::Explore;
    return go(MissionState::PATH_PLANNING, "E1", reason + ", explore a frontier");
  }
  if (ctx_.phase == Phase::Route) {  // bins not read yet: back to the bin view (S14 after bin_view_tries)
    return to_bin_view(row, reason + ", bins not read yet");
  }
  if (q_.home_known()) {
    set_task(q_.home_task());
    ctx_.phase = Phase::Return;
    return go(MissionState::PATH_PLANNING, "E2", reason + ", back to the start");
  }
  return go(MissionState::DONE, row, reason + ", done");
}

// After a scan (row "S1"): S1 / S2 if there is something to do, else S5 / S6. Another row (S4, or one that decided
// without a scan, see decide()) labels the S1 / S2 outcome itself.
std::optional<Transition> MissionStateMachine::usable_target_or_viewpoint(const std::string & row)
{
  const bool after_scan = row == "S1";
  update_phase();
  if (q_.bins_confirmed()) {
    ctx_.bin_view_retries = 0;
  }
  if (ctx_.phase == Phase::Route) {
    if (ctx_.holding && !q_.knows_bin_for_held_object()) {  // S13
      return to_bin_view("S13", "holding, bin material unknown");
    }
    if (!ctx_.holding) {
      // S11: record what was seen and drive on toward the bins. The route phase only reads the bin tags; objects are
      // picked after all three tags are read (no S12 since 2026-12-09), except one that blocks the way (P9).
      if (q_.viewpoints_left(ctx_.viewpoint_index)) {
        set_task(q_.viewpoint_task(ctx_.viewpoint_index));
        ++ctx_.viewpoint_index;
        return go(MissionState::PATH_PLANNING, "S11", "objects recorded, on along the route");
      }
      // S15: route used up, bin tags not read yet: go to the bin fronts.
      return to_bin_view("S15", "route used up, bins not read yet");
    }
  }
  if (ctx_.phase != Phase::Route && q_.viewpoint_count() > 0 && !q_.bins_confirmed()) {  // S14: out of the
    // route phase without the tags (in the route phase a held object whose bin is read goes there, S2)
    return bin_view_retry_or_f30("S14", "bin tags not read");  // S17, else S14
  }
  if (!ctx_.holding && q_.has_pickable_object()) {
    if (ctx_.phase == Phase::Explore) {
      ctx_.phase = Phase::Deliver;
    }
    set_task(q_.next_object_task());
    return go(MissionState::PATH_PLANNING, after_scan ? "S1" : row, "object to pick");
  }
  if (ctx_.holding && q_.knows_bin_for_held_object()) {
    set_task(q_.bin_task());
    ctx_.search_bins = false;
    return go(MissionState::PATH_PLANNING, after_scan ? "S2" : row, "bin for the held object");
  }
  return next_viewpoint_or_done(q_.viewpoints_left(ctx_.viewpoint_index) ? "S5" : "S6", "nothing usable here");
}

// P2-P5 (also P7 by D1)
std::optional<Transition> MissionStateMachine::plan_failed(const std::string & row, const std::string & why)
{
  auto & t = ctx_.task;
  if ((t.kind == TaskKind::Object || t.kind == TaskKind::Bin) && t.attempt + 1 < limits_.plan_attempts) {
    ++t.attempt;
    return go(MissionState::PATH_PLANNING, row == "P7" ? row : "P2", why + ", next approach direction");
  }
  // P9: empty-handed, no way to a viewpoint or an object, and a recorded object blocks it. Every floor object goes
  // into a bin anyway: pick the blocking one (it is carried to the bins, which clears the way).
  if (!ctx_.holding && (t.kind == TaskKind::SearchViewpoint || t.kind == TaskKind::Object)) {
    const int32_t blocker = q_.blocking_object(t);
    if (blocker >= 0 && !(t.kind == TaskKind::Object && blocker == t.target_id)) {
      set_task(q_.object_task(blocker));
      if (ctx_.phase == Phase::Explore) {
        ctx_.phase = Phase::Deliver;
      }
      return go(MissionState::PATH_PLANNING, "P9",
        why + ", object " + std::to_string(blocker) + " blocks the way: pick it");
    }
  }
  // X1: carrying, no way to the bin (or the bin view) and a recorded object blocks it. It has to go into a bin
  // anyway: put the held object down behind and carry the blocking one instead.
  if (ctx_.holding && (t.kind == TaskKind::Bin || t.kind == TaskKind::SearchViewpoint) &&
    ctx_.swaps < limits_.swaps)
  {
    const int32_t blocker = q_.blocking_object(t);
    if (blocker >= 0 && blocker != ctx_.held_object_id) {
      ++ctx_.swaps;
      ctx_.swap_target = blocker;
      ctx_.dropping = true;
      return go(MissionState::PLACE, "X1",
        why + ", object " + std::to_string(blocker) + " blocks the way: put the held object down behind");
    }
  }
  // P11: every approach direction failed from here (a pick or a bin front in a corner): back out further along the way
  // it came in (planning_master) and try every direction once more, before giving the target up or F40.
  if ((t.kind == TaskKind::Object || t.kind == TaskKind::Bin) && t.backed_further < limits_.back_further) {
    ++t.backed_further;
    t.attempt = 0;
    ctx_.back_further = true;
    return go(MissionState::PATH_PLANNING, "P11",
      why + ", no path from here: back out further along the way in and plan again");
  }
  switch (t.kind) {
    case TaskKind::Object:
      q_.mark_unreachable(t.target_id, "no path");
      return next_object_or_search(row == "P7" ? row : "P3", why + ", object unreachable");
    case TaskKind::SearchViewpoint:
      if (t.target_id >= kBinCheck) {  // bin front unreachable: try another bin (S14 / S16 after the tries)
        q_.mark_bin_checked(t.target_id - kBinCheck);
        return to_bin_view(row == "P7" ? row : "P4", why + ", bin front skipped");
      }
      if (t.target_id < 0) {
        q_.skip_frontier(t, FrontierSkip::Unreachable);
        if (ctx_.frontier_goals > 0) {
          --ctx_.frontier_goals;  // not driven
        }
        ++ctx_.frontier_skips;
      }
      return next_viewpoint_or_done(row == "P7" ? row : "P4", why + ", viewpoint skipped");
    case TaskKind::Home:
      if (t.attempt + 1 < limits_.plan_attempts) {  // E5: rotate free and plan again (a box may have appeared)
        ++t.attempt;
        ctx_.unstick = true;
        return go(MissionState::PATH_PLANNING, "E5", why + ", unstick and plan home again");
      }
      return go(MissionState::DONE, "E4", why + ", start pose unreachable, done here");  // E4
    case TaskKind::Bin: {
        // P10: an object blocks the way and cannot be picked or swapped (swaps used up, or marked unreachable).
        const int32_t blocker = q_.blocking_object(t, true);
        if (blocker >= 0) {
          return fault(FaultCode::F42_ROUTE_BLOCKED,
            "object " + std::to_string(blocker) + " blocks the way to the bin: " + why, "P10");
        }
        return fault(FaultCode::F40_NO_PATH, "no path to the bin: " + why, row == "P7" ? row : "P5");
      }
    default:
      return fault(FaultCode::F40_NO_PATH, why, row);
  }
}

// C4 / C5 (and C2 when fine approach is used up)
std::optional<Transition> MissionStateMachine::cannot_grasp(const std::string & row, const std::string & why)
{
  auto & t = ctx_.task;
  if (t.attempt + 1 < limits_.plan_attempts) {
    ++t.attempt;
    return go(MissionState::PATH_PLANNING, row == "C2" ? row : "C4", why + ", approach from another direction");
  }
  q_.mark_unreachable(t.target_id, why);
  return next_object_or_search(row == "C2" ? row : "C5", why + ", object unreachable");
}

// S3 / S4 and C6: look again from closer, or give up on the object.
std::optional<Transition> MissionStateMachine::unclear_object(int32_t object_id, const std::string & row)
{
  auto & n = ctx_.reobserve_count[object_id];
  if (n < limits_.reobserve) {
    ++n;
    set_task(q_.object_task(object_id));
    ctx_.task.reobserve = true;
    return go(MissionState::PATH_PLANNING, row == "C6" ? row : "S3", "class unclear, look again from closer");
  }
  q_.mark_unreachable(object_id, "class unclear");
  if (row == "C6") {
    return next_object_or_search(row, "class unclear, object skipped");
  }
  return usable_target_or_viewpoint("S4");
}

// K5 / K10
std::optional<Transition> MissionStateMachine::after_retreat(const std::string & row, const std::string & what)
{
  switch (ctx_.after_retreat) {
    case AfterRetreat::Bin: return to_bin_or_search(row, what);
    case AfterRetreat::Blocker:  // X3
      set_task(q_.object_task(ctx_.swap_target));
      ctx_.swap_target = -1;
      return go(MissionState::PATH_PLANNING, "X3", what + ", pick the object that blocked the way");
    case AfterRetreat::Done:
      if (q_.home_known()) {  // K12
        set_task(q_.home_task());
        ctx_.phase = Phase::Return;
        return go(MissionState::PATH_PLANNING, "K12", what + ", goal reached, back to the start");
      }
      return go(MissionState::DONE, row, what + ", goal reached");
    default: return next_object_or_search(row, what);
  }
}

bool MissionStateMachine::may_put_down_to_turn() const
{
  return ctx_.holding && ctx_.held_object_id >= 0 && !ctx_.dropping &&
         !ctx_.turn_drops.count(ctx_.held_object_id);
}

// ---- dispatch -----------------------------------------------------------------------------------------

std::optional<Transition> MissionStateMachine::handle(const Event & e)
{
  // Rule 9.2.2-1: module results of an older request are dropped.
  if (e.module != Module::None && e.request_id != ctx_.request_id) {
    return std::nullopt;
  }
  if (auto t = handle_global(e)) {
    return t;
  }
  switch (state_) {
    case MissionState::WAIT: return handle_wait(e);
    case MissionState::SEARCH: return handle_search(e);
    case MissionState::PATH_PLANNING: return handle_planning(e);
    case MissionState::PATH_TRACKING: return handle_tracking(e);
    case MissionState::PICK: return handle_pick(e);
    case MissionState::PLACE: return handle_place(e);
    case MissionState::FAULT: return handle_fault(e);
    default: return std::nullopt;  // DONE ignores everything but G3 (D8)
  }
}

std::optional<Transition> MissionStateMachine::handle_global(const Event & e)
{
  if (e.type == EventType::MissionReset) {  // G3, any state
    const auto goal = ctx_.objects_goal;
    ctx_ = MissionContext();
    ctx_.objects_goal = goal;
    return go(MissionState::WAIT, "G3", "mission reset", true);
  }
  if (state_ == MissionState::WAIT || state_ == MissionState::DONE) {
    return std::nullopt;
  }
  if (e.type == EventType::HwNotRun) {  // G1, context kept
    return go(MissionState::WAIT, "G1", "hardware left RUN", true);
  }
  if (e.type == EventType::GripLost && ctx_.holding &&
    (state_ == MissionState::PATH_PLANNING || state_ == MissionState::PATH_TRACKING))
  {  // G2
    ctx_.holding = false;
    q_.mark_detected(ctx_.held_object_id);
    q_.object_lost(ctx_.held_object_id, LostCause::DroppedCarrying);
    return fault(FaultCode::F22_DROPPED, "gripper empty while carrying", "G2");
  }
  return std::nullopt;
}

std::optional<Transition> MissionStateMachine::handle_wait(const Event & e)
{
  if (e.type != EventType::HwRun) {
    return std::nullopt;
  }
  ctx_.fault = FaultCode();
  ctx_.recoverable = true;
  ctx_.dropping = false;  // a put-down stopped by G1: the gripper is measured again below (D7)
  ctx_.swap_target = -1;
  const bool first_start = !ctx_.started;
  if (!ctx_.started) {
    ctx_.started = true;
    q_.remember_home();
  }
  if (ctx_.objects_placed >= ctx_.objects_goal) {  // W1
    return go(MissionState::DONE, "W1", "goal already reached");
  }
  if (q_.gripper_holds_object()) {  // W2, measured gripper wins over the context (D7)
    ctx_.holding = true;
    return to_bin_or_search("W2", "resume holding an object");
  }
  ctx_.holding = false;  // W3
  if (!limits_.scan_at_stops && limits_.scan_at_start && first_start) {
    return go(MissionState::SEARCH, "W3", "start: scan in place");
  }
  if (!limits_.scan_at_stops) {
    auto t = decide("W3");
    if (t) {
      t->reason = "start or resume: " + t->reason;
    }
    return t;
  }
  return go(MissionState::SEARCH, "W3", "start or resume");
}

std::optional<Transition> MissionStateMachine::handle_search(const Event & e)
{
  if (e.module != Module::Search) {
    return std::nullopt;
  }
  if (e.type == EventType::Timeout) {  // S8
    return fault(FaultCode::F12_CAMERA_POSE_INVALID, "search timeout", "S8");
  }
  if (e.type == EventType::Error) {  // S9
    return fault(FaultCode::F90_MODULE_ERROR, "search: " + e.detail, "S9");
  }
  if (e.type != EventType::SearchResult) {
    return std::nullopt;
  }
  const auto & code = e.fault.code;
  if (is_hardware_code(code)) {  // S10 (rule 9.2.2-5): e.g. H03 camera stopped, no recovery (R2)
    ctx_.fault = e.fault;
    return go(MissionState::FAULT, "S10", code + " " + e.fault.detail);
  }
  if (code == FaultCode::F12_CAMERA_POSE_INVALID) {  // S7
    return fault(code, e.fault.detail, "S7", false);
  }
  if (code == FaultCode::F11_CLASS_UNCLEAR) {  // S3 / S4
    return unclear_object(e.object_id, "S3");
  }
  if (code == FaultCode::F10_NOTHING_FOUND) {  // S5 / S6
    // Nothing new in this scan, but what is already known can still give work (the tag-only scan in front of a
    // bin finds no objects by design): the held object goes to its bin (S2) or on to the bin fronts while the
    // tags are unread (S13); out of the route phase a recorded object is picked (S1). The route phase itself
    // records objects and drives on (S5), as before.
    update_phase();
    if (ctx_.holding || (ctx_.phase != Phase::Route && q_.has_pickable_object())) {
      return usable_target_or_viewpoint("S1");
    }
    return next_viewpoint_or_done(q_.viewpoints_left(ctx_.viewpoint_index) ? "S5" : "S6", "nothing found");
  }
  if (!code.empty()) {
    return fault(FaultCode::F90_MODULE_ERROR, "search returned " + code, "S9");
  }
  return usable_target_or_viewpoint("S1");  // S1 / S2 / S5 / S6
}

std::optional<Transition> MissionStateMachine::handle_planning(const Event & e)
{
  if (e.module != Module::Plan) {
    return std::nullopt;
  }
  if (e.type == EventType::Timeout) {  // P7 (D1: like no path)
    return plan_failed("P7", "planning timeout");
  }
  if (e.type == EventType::Error) {  // P8
    return fault(FaultCode::F90_MODULE_ERROR, "planner: " + e.detail, "P8");
  }
  if (e.type != EventType::PlanResult) {
    return std::nullopt;
  }
  if (e.put_down) {  // X4: no room to turn here and none ahead: back up, put the held object down behind
    if (!may_put_down_to_turn()) {
      return std::nullopt;  // planning_master asks only when allowed
    }
    ctx_.turn_drops.insert(ctx_.held_object_id);
    ctx_.dropping = true;
    ctx_.swap_target = -1;
    return go(MissionState::PLACE, "X4", e.detail + ": back up and put the held object down behind");
  }
  if (e.path_found && e.footprint_ok) {  // P1
    ctx_.unstick = false;
    return go(MissionState::PATH_TRACKING, "P1", "path found");
  }
  if (e.nav2_error == kNav2StartOccupied && !ctx_.task.start_occupied_retried) {  // P6 (D3)
    ctx_.task.start_occupied_retried = true;
    ctx_.unstick = true;
    return go(MissionState::PATH_PLANNING, "P6", "robot on an occupied cell, unstick and plan again");
  }
  return plan_failed("P2", e.path_found ? "path collides with the footprint" : "no path");
}

std::optional<Transition> MissionStateMachine::handle_tracking(const Event & e)
{
  if (e.module != Module::Track) {
    return std::nullopt;
  }
  const bool retreat = ctx_.task.kind == TaskKind::Retreat;
  if (e.type == EventType::Error) {  // K11
    return fault(FaultCode::F90_MODULE_ERROR, "tracker: " + e.detail, "K11");
  }
  // K15: driving to a bin front whose tag got read on the way (or right before arriving): that look is done, no
  // scan there; decide the next step as after the look (user 2026-12-13: it drove on and looked again).
  if (e.type == EventType::TrackResult &&
    (e.track == TrackOutcome::TargetSeen || e.track == TrackOutcome::Arrived) &&
    ctx_.task.kind == TaskKind::SearchViewpoint && ctx_.task.target_id >= kBinCheck &&
    q_.bin_material_known(ctx_.task.target_id - kBinCheck))
  {
    const int32_t bin = ctx_.task.target_id - kBinCheck;
    q_.mark_bin_checked(bin);
    auto t = decide("K15");
    if (t) {
      t->cancel_requests = true;  // stop the drive (TargetSeen comes while it still runs)
      t->reason += " (bin " + std::to_string(bin) + " tag read on the way)";
    }
    return t;
  }
  // K16: driving to an exploration frontier and an object got recorded (class decided) on the way: pick it now
  // (user 2026-12-13), no frontier scan first.
  if (e.type == EventType::TrackResult && e.track == TrackOutcome::TargetSeen &&
    ctx_.task.kind == TaskKind::SearchViewpoint && ctx_.task.target_id < 0)
  {
    q_.skip_frontier(ctx_.task, FrontierSkip::Visited);
    auto t = decide("K16");
    if (t) {
      t->cancel_requests = true;
      t->reason += " (object recorded on the way)";
    }
    return t;
  }
  if (e.type == EventType::TrackResult && e.track == TrackOutcome::Arrived) {
    switch (ctx_.task.kind) {
      case TaskKind::Object:
        if (ctx_.task.reobserve) {  // K1
          ctx_.task.reobserve = false;
          return go(MissionState::SEARCH, "K1", "arrived to look again");
        }
        return go(MissionState::PICK, "K2", "arrived at the object");  // K2
      case TaskKind::Bin: return go(MissionState::PLACE, "K3", "arrived at the bin");
      case TaskKind::SearchViewpoint:
        if (ctx_.task.target_id >= kBinCheck) {
          q_.mark_bin_checked(ctx_.task.target_id - kBinCheck);
        }
        if (ctx_.task.target_id < 0) {
          // A frontier is visited once: if the scan from here cannot see it (behind a corner), it would be
          // chosen again and again. Forgetting floor near it later (object_lost) offers it again.
          q_.skip_frontier(ctx_.task, FrontierSkip::Visited);
        }
        if (!limits_.scan_at_stops && ctx_.task.target_id < kBinCheck) {  // seen while driving: decide
          if (limits_.scan_at_frontiers && ctx_.task.target_id < 0) {
            return go(MissionState::SEARCH, "K4", "arrived at a frontier: scan here");
          }
          return decide("K4");
        }
        return go(MissionState::SEARCH, "K4", "arrived at the viewpoint");
      case TaskKind::Retreat: return after_retreat("K5");
      case TaskKind::Home: return go(MissionState::DONE, "K13", "back at the start");
      default: return std::nullopt;
    }
  }
  if (retreat) {  // K10: a failed retreat is skipped
    if ((e.type == EventType::TrackResult && e.track == TrackOutcome::BackupFailed) ||
      e.type == EventType::Timeout)
    {
      return after_retreat("K10");
    }
    return std::nullopt;
  }
  const bool blocked = e.type == EventType::TrackResult && e.track == TrackOutcome::PathBlocked;
  if (blocked && ctx_.task.blocked < limits_.blocked_replans) {  // K14: replan now, before reaching it
    ++ctx_.task.blocked;
    return go(MissionState::PATH_PLANNING, "K14", "path blocked ahead, replan", true);
  }
  const bool stuck = e.type == EventType::TrackStuck;
  const bool nav2_failed = e.type == EventType::TrackResult &&
    (e.track == TrackOutcome::Nav2Failed || e.track == TrackOutcome::PathBlocked);
  const bool timeout = e.type == EventType::Timeout;  // D2: like stuck
  if (!stuck && !nav2_failed && !timeout) {
    return std::nullopt;
  }
  if (ctx_.task.replans < limits_.track_replans) {  // K6 / K7 / K8
    ++ctx_.task.replans;
    if (stuck) {
      ctx_.unstick = true;
      return go(MissionState::PATH_PLANNING, "K6", "stuck, unstick and replan", true);
    }
    if (nav2_failed) {
      return go(MissionState::PATH_PLANNING, "K7", "Nav2 failed, replan");
    }
    return go(MissionState::PATH_PLANNING, "K8", "tracking timeout, replan", true);
  }
  return fault(
    FaultCode::F41_TRACKING_FAILED, stuck ? "stuck" : nav2_failed ? "Nav2 failed" : "timeout", "K9",
    stuck || timeout);
}

std::optional<Transition> MissionStateMachine::handle_pick(const Event & e)
{
  if (e.module != Module::Pick) {
    return std::nullopt;
  }
  const int32_t id = ctx_.task.target_id;
  if (e.type == EventType::Timeout) {  // C11 (D6)
    return fault(FaultCode::F90_MODULE_ERROR, "pick timeout", "C11");
  }
  if (e.type == EventType::Error) {  // C12
    return fault(FaultCode::F90_MODULE_ERROR, "pick: " + e.detail, "C12");
  }
  if (e.type != EventType::PickResult) {
    return std::nullopt;
  }
  if (is_hardware_code(e.fault.code)) {  // C10
    ctx_.fault = e.fault;
    return go(MissionState::FAULT, "C10", e.fault.code + " " + e.fault.detail);
  }
  if (e.stage == CheckStage::Check) {
    switch (e.reason) {
      case CheckReason::NotInReach: {
        auto & n = ctx_.fine_approach[id];
        if (n < limits_.fine_approach) {  // C1
          ++n;
          set_task(q_.object_task(id));
          return go(MissionState::PATH_PLANNING, "C1", "out of reach, approach again");
        }
        return cannot_grasp("C2", "out of reach after fine approaches");  // C2
      }
      case CheckReason::NotFound:  // C3
        q_.mark_detected(id);
        q_.object_lost(id, LostCause::PickNotFound);
        return go(MissionState::SEARCH, "C3", "object not where expected");
      case CheckReason::NoView:  // C13: the camera could not check: the object keeps its position, not lost
        return fault(FaultCode::F12_CAMERA_POSE_INVALID, "pick check: " + e.detail, "C13");
      case CheckReason::ClassUnknown:  // C6
        return unclear_object(id, "C6");
      case CheckReason::CannotGrasp:  // C4 / C5
        return cannot_grasp("C4", "cannot grasp");
      default:
        return fault(FaultCode::F90_MODULE_ERROR, "pick check without a reason", "C12");
    }
  }
  if (e.success) {  // C7 (D5: success wins over a fault code)
    ctx_.holding = true;
    ctx_.held_object_id = id;
    q_.mark_picked(id);
    // No retreat (2026-12-09): the robot turns in place; PATH_PLANNING entry makes room to turn if needed.
    return to_bin_or_search("C7", "picked");
  }
  if (e.fault.code == FaultCode::F21_GRASP_MISSED) {
    auto & n = ctx_.grasp_attempts[id];
    if (n < limits_.grasp_retries) {  // C8
      ++n;
      return go(MissionState::PICK, "C8", "missed, try again");
    }
    q_.mark_unreachable(id, "grasp failed");  // C9
    if (!limits_.scan_at_stops) {
      return decide("C9");
    }
    return go(MissionState::SEARCH, "C9", "missed too often, object skipped");
  }
  if (e.fault.code == FaultCode::F20_CANNOT_GRASP) {
    return cannot_grasp("C4", "cannot grasp");
  }
  return fault(  // D4: failure without a usable code
    FaultCode::F90_MODULE_ERROR, "pick failed with code '" + e.fault.code + "'", "C12");
}

std::optional<Transition> MissionStateMachine::handle_place(const Event & e)
{
  if (e.module != Module::Place) {
    return std::nullopt;
  }
  const bool put_down = ctx_.dropping;  // on the floor (X1, X4), not into a bin: where it falls if it fails
  if (e.type == EventType::Timeout || e.type == EventType::Error) {
    ctx_.dropping = false;  // also a put-down (X1): recovery keeps or re-measures what is held
    ctx_.swap_target = -1;
  }
  if (e.type == EventType::Timeout) {  // L8 (D6)
    return fault(FaultCode::F90_MODULE_ERROR, "place timeout", "L8");
  }
  if (e.type == EventType::Error) {  // L9
    return fault(FaultCode::F90_MODULE_ERROR, "place: " + e.detail, "L9");
  }
  if (e.type != EventType::PlaceResult) {
    return std::nullopt;
  }
  if (ctx_.dropping) {
    ctx_.dropping = false;
    if (e.success) {  // X2 (swap: then the blocking object, X3) / X5 (room to turn: then the next task, K5)
      const bool swap = ctx_.swap_target >= 0;
      q_.mark_dropped(ctx_.held_object_id);
      ctx_.holding = false;
      ctx_.held_object_id = -1;
      set_retreat(swap ? AfterRetreat::Blocker : AfterRetreat::Next);
      return go(MissionState::PATH_TRACKING, swap ? "X2" : "X5", "put down behind, retreat");
    }
    ctx_.swap_target = -1;
  }
  if (is_hardware_code(e.fault.code)) {  // L7
    ctx_.fault = e.fault;
    return go(MissionState::FAULT, "L7", e.fault.code + " " + e.fault.detail);
  }
  const int32_t bin = ctx_.task.target_id;
  if (e.stage == CheckStage::Check) {
    if (q_.bin_from_config(bin)) {
      // F30 policy (b): read its tag once more from its front, farther and with the full scan (L10); else L2.
      if (ctx_.bin_view_retries < limits_.bin_view_retries && q_.recheck_bin(bin)) {
        const Task check = q_.bin_check_task();
        if (check.target_id >= 0) {
          ++ctx_.bin_view_retries;
          ctx_.bin_view_tries = limits_.bin_view_tries;  // this one look only (still unread: S14)
          ctx_.search_bins = true;
          set_task(check);
          ctx_.bin_view_wide = true;
          return go(MissionState::PATH_PLANNING, "L10", "configured bin not confirmed, read its tag once more");
        }
      }
      return fault(FaultCode::F30_CANNOT_PLACE, "configured bin not found or wrong class", "L2");  // L2
    }
    q_.forget_bin(bin);  // L1
    ctx_.search_bins = true;
    return go(MissionState::SEARCH, "L1", "detected bin not confirmed, search for bins");
  }
  if (e.success) {  // L3 / L4
    ctx_.place_retries = 0;
    ctx_.holding = false;
    q_.mark_placed(ctx_.held_object_id);
    ++ctx_.objects_placed;
    if (!q_.bins_confirmed()) {
      // Bin tags still unread (route phase, a P9 / X1 object): one object fewer on the floor may have opened a bin
      // front that was cut off, so the bin fronts get their looks again (bounded: one reset per placed object).
      ctx_.bin_view_tries = 0;
      ctx_.bin_view_retries = 0;
      q_.retry_bin_checks();
    }
    const bool done = ctx_.objects_placed >= ctx_.objects_goal;
    ctx_.after_retreat = done ? AfterRetreat::Done : AfterRetreat::Next;   // no retreat (2026-12-09), same next step
    return after_retreat(done ? "L4" : "L3", "placed");
  }
  if (e.fault.code == FaultCode::F31_PLACE_MISSED) {  // L5
    ctx_.holding = false;
    q_.mark_detected(ctx_.held_object_id);
    q_.object_lost(ctx_.held_object_id, put_down ? LostCause::PutDownFailed : LostCause::PlaceMissed);
    return go(MissionState::SEARCH, "L5", put_down ? "fell while put down" : "fell outside the bin");
  }
  if (e.fault.code == FaultCode::F22_DROPPED) {  // L6
    ctx_.holding = false;
    q_.mark_detected(ctx_.held_object_id);
    q_.object_lost(ctx_.held_object_id, put_down ? LostCause::PutDownFailed : LostCause::DroppedAtPlace);
    return fault(FaultCode::F22_DROPPED, put_down ? "dropped while put down" : "dropped before the bin", "L6");
  }
  if (e.fault.code == FaultCode::F30_CANNOT_PLACE && !put_down) {
    // F30 policy (b): the executor cannot put it into this bin from here. Once per held object approach the bin from
    // the next direction (L11); then F30 without recovery (L12).
    if (ctx_.place_retries < limits_.place_retries && ctx_.task.kind == TaskKind::Bin &&
      ctx_.task.attempt + 1 < limits_.plan_attempts)
    {
      ++ctx_.place_retries;
      ++ctx_.task.attempt;
      return go(MissionState::PATH_PLANNING, "L11", "the executor cannot place from here, next approach direction");
    }
    return fault(FaultCode::F30_CANNOT_PLACE, "the executor cannot place into the bin: " + e.fault.detail, "L12");
  }
  return fault(FaultCode::F90_MODULE_ERROR, "place failed with code '" + e.fault.code + "'", "L9");
}

std::optional<Transition> MissionStateMachine::handle_fault(const Event & e)
{
  if (e.module != Module::Recovery) {
    return std::nullopt;
  }
  if (e.type == EventType::Timeout || e.type == EventType::Error ||
    (e.type == EventType::RecoveryResult && !e.success))
  {  // R3 / R4
    ctx_.recoverable = false;
    auto t = go(MissionState::FAULT, e.type == EventType::RecoveryResult ? "R3" : "R4", "recovery failed");
    t->run_entry = false;
    return t;
  }
  if (e.type != EventType::RecoveryResult) {
    return std::nullopt;
  }
  const auto & code = ctx_.fault.code;
  if (is_hardware_code(code) || code == FaultCode::F30_CANNOT_PLACE || code == FaultCode::F42_ROUTE_BLOCKED ||
    ctx_.fault_count > limits_.faults_per_mission)
  {  // R2
    ctx_.recoverable = false;
    auto t = go(MissionState::FAULT, "R2", "not recoverable (" + code + ", fault " +
      std::to_string(ctx_.fault_count) + ")");
    t->run_entry = false;
    return t;
  }
  // R1: a fresh round of approach directions. After P5 (F40) the failed round has used them all, and the same task
  // would otherwise plan its last direction again (set_task keeps the attempt) and fail at once, every recovery.
  ctx_.task.attempt = 0;
  ctx_.task.start_occupied_retried = false;
  if (ctx_.holding) {  // R1
    return to_bin_or_search("R1", "recovered while holding");
  }
  // A dropped object (G2, L6) is looked for where it fell, also without scans at stops (like C3 and L5).
  const bool dropped = code == FaultCode::F22_DROPPED;
  if (!limits_.scan_at_stops && !dropped) {
    return decide("R1");
  }
  return go(MissionState::SEARCH, "R1", dropped ? "recovered, look for the dropped object" : "recovered");
}

}  // namespace logicat_mission
