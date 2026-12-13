// Shared types of the LogiCat state machines. Design: docs/state-machine-design.md
//   section 9.1 (mission context), 9.2.1 (event list), 7 (fault codes, in logicat_interfaces/FaultCode).
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "logicat_interfaces/msg/fault_code.hpp"
#include "logicat_interfaces/msg/hw_state.hpp"
#include "logicat_interfaces/msg/mission_state.hpp"

namespace logicat_mission
{
using FaultCode = logicat_interfaces::msg::FaultCode;
using HwState = logicat_interfaces::msg::HwState;
using MissionState = logicat_interfaces::msg::MissionState;

inline FaultCode make_fault(const std::string & code, const std::string & detail)
{
  FaultCode f;
  f.code = code;
  f.detail = detail;
  return f;
}

// H codes go to the hardware state machine, F codes stay in the mission state machine.
inline bool is_hardware_code(const std::string & code) {return !code.empty() && code[0] == 'H';}

inline const char * hw_state_name(uint8_t s)
{
  switch (s) {
    case HwState::IDLE: return "IDLE";
    case HwState::RUN: return "RUN";
    case HwState::FAULT: return "FAULT";
    default: return "?";
  }
}

inline const char * mission_state_name(uint8_t s)
{
  switch (s) {
    case MissionState::WAIT: return "WAIT";
    case MissionState::SEARCH: return "SEARCH";
    case MissionState::PATH_PLANNING: return "PATH_PLANNING";
    case MissionState::PATH_TRACKING: return "PATH_TRACKING";
    case MissionState::PICK: return "PICK";
    case MissionState::PLACE: return "PLACE";
    case MissionState::FAULT: return "FAULT";
    case MissionState::DONE: return "DONE";
    default: return "?";
  }
}

inline std::string join(const std::vector<std::string> & v, const char * sep = "; ")
{
  std::ostringstream o;
  for (size_t i = 0; i < v.size(); ++i) {
    o << (i ? sep : "") << v[i];
  }
  return o.str();
}

// ---- mission state machine (section 9) ---------------------------------------------------------------

enum class TaskKind : uint8_t
{
  None = MissionState::TASK_NONE,
  SearchViewpoint = MissionState::TASK_SEARCH_VIEWPOINT,
  Object = MissionState::TASK_OBJECT,
  Bin = MissionState::TASK_BIN,
  Retreat = MissionState::TASK_RETREAT,
  Home = MissionState::TASK_HOME,
};

// Mission phase (docs/mission-flow.md). Route: drive toward the bins along the viewpoints and only record
// objects (the third object is picked at once). Deliver: bin materials known, carry recorded objects.
// Explore: frontier search for objects not seen yet. Return: back to the start pose.
enum class Phase : uint8_t
{
  Route = MissionState::PHASE_ROUTE,
  Deliver = MissionState::PHASE_DELIVER,
  Explore = MissionState::PHASE_EXPLORE,
  Return = MissionState::PHASE_RETURN,
};

// Blocker: after putting the held object down (swap, X2), pick the object that blocked the way.
enum class AfterRetreat : uint8_t {Bin, Next, Done, Blocker};

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

// SearchViewpoint tasks with target_id >= kBinCheck stand in front of bin (target_id - kBinCheck) to read its
// AprilTag: the tag is read only from the front, facing it.
constexpr int32_t kBinCheck = 1000;

// Nav2 ComputePathToPose error: the robot stands on an occupied cell (D3). Kept as a number so the pure
// state machine does not depend on nav2_msgs.
constexpr uint16_t kNav2StartOccupied = 205;

// Retry limits (parameters, docs 9.4). A counter below its limit allows one more try.
struct MissionLimits
{
  uint8_t plan_attempts{8};      // approach direction variants per Object/Bin task (P2, C4)
  uint8_t track_replans{2};      // replans per task (K6-K8)
  uint8_t reobserve{2};          // closer looks per unclear object (S3, C6)
  uint8_t grasp_retries{3};      // F21 retries per object (C8)
  uint8_t fine_approach{2};      // re-approaches when out of reach (C1)
  uint8_t faults_per_mission{3}; // recoverable mission faults (R1)
  uint8_t frontier_goals{20};    // frontier drives per mission (E1), then home
  uint8_t frontier_skips{30};    // unreachable frontiers per mission (P4), then home
  uint8_t blocked_replans{5};    // replans per task because the path ahead became blocked (K14)
  uint8_t swaps{2};              // per mission: put the held object down to carry the blocking one (X1)
  // P11: every approach direction of an Object/Bin task failed to plan: back out further along the way it came in and
  // try them all once more (2026-12-11, seed 1: picked in a corner, every path from there hit the padding). 0 = off.
  uint8_t back_further{1};
  uint8_t bin_view_tries{6};     // drives to bin fronts to read their tags before F30 (S14)
  // F30 policy (b), user decision 2026-12-07: look once more before stopping.
  uint8_t bin_view_retries{1};   // S14 / L2: one more bin-front look, from farther with the full scan (S17, L10)
  uint8_t place_retries{1};      // executor F30 at a bin: one more approach direction per held object (L11)
  // true: stop and scan (SEARCH) at the start, at viewpoints and frontiers (the transition table of the design).
  // false (planning_master default): objects are detected while driving; SEARCH only when an object was lost while
  // picking (C3, L5, G2 ...), plus one tag look in front of a bin.
  bool scan_at_stops{true};
  // With scan_at_stops false: true = one full scan in place at the first start (W3 -> SEARCH, objects and bin tags),
  // then on as with false. Not on a resume (/hw/start after WAIT) nor after the first start. Mission order 2026-12-10.
  bool scan_at_start{false};
  // With scan_at_stops false: true = stop and scan (SEARCH, full) on arriving at an exploration frontier. Driving
  // views cut most objects at the image border (user 2026-12-13: stopped scans found them).
  bool scan_at_frontiers{false};
};

struct Task
{
  TaskKind kind{TaskKind::None};
  int32_t target_id{-1};   // FloorObject.id (Object) or bin index (Bin)
  Pose2D goal;             // map frame
  uint8_t attempt{0};      // approach direction variant; reset only when the task changes
  uint8_t replans{0};      // reset only when the task changes
  uint8_t blocked{0};      // K14 replans (path blocked ahead), reset only when the task changes
  bool reobserve{false};   // Object task to look again from closer (F11)
  bool start_occupied_retried{false};  // D3: one unstick + replan per task
  uint8_t backed_further{0};  // P11 back-outs, reset only when the task changes
};

// Section 9.1. Survives WAIT (hardware left RUN); cleared only by /mission/reset.
struct MissionContext
{
  Phase phase{Phase::Route};
  bool started{false};                        // home pose remembered (first W2 / W3)
  Task task;
  AfterRetreat after_retreat{AfterRetreat::Next};
  bool holding{false};
  int32_t held_object_id{-1};
  size_t viewpoint_index{0};
  bool unstick{false};                        // rotate free before the next planning request (K6, P6)
  bool back_further{false};                   // back out further along the way in before the next plan (P11)
  bool search_bins{false};                    // next SEARCH also looks for recycle bins (common rule, L1)
  std::map<int32_t, uint8_t> grasp_attempts;  // per object
  std::map<int32_t, uint8_t> reobserve_count; // per object
  std::map<int32_t, uint8_t> fine_approach;   // per object
  uint8_t fault_count{0};
  uint8_t frontier_goals{0};                  // E1 drives so far (unreachable ones not counted)
  uint8_t frontier_skips{0};
  bool dropping{false};                       // PLACE puts the held object on the floor behind (X1)
  int32_t swap_target{-1};                    // object that blocked the way, picked next (X2)
  uint8_t swaps{0};
  std::set<int32_t> turn_drops;               // objects put down once to make room for a turn (X4)
  uint8_t bin_view_tries{0};                  // drives to bin fronts so far
  uint8_t bin_view_retries{0};                // S17 / L10 looks since the bins were last all confirmed
  bool bin_view_wide{false};                  // the next bin-front look is a retry: full scan (reset by set_task)
  uint8_t place_retries{0};                   // L11 for the held object
  uint8_t objects_placed{0};
  uint8_t objects_goal{3};
  FaultCode fault;
  bool recoverable{true};
  uint64_t request_id{0};                     // last request sent by the current state (rule 9.2.2-1)
};

// Section 9.2.1. Module results carry their payload in the module-specific fields.
enum class EventType : uint8_t
{
  HwRun, HwNotRun, MissionReset,
  SearchResult, PlanResult, TrackResult, TrackStuck, PickResult, PlaceResult, RecoveryResult,
  GripLost,
  Timeout,  // <module>.timeout
  Error,    // <module>.error (no server, rejected, aborted by someone else, inconsistent result)
};

enum class Module : uint8_t {None, Search, Plan, Track, Pick, Place, Recovery};

// PathBlocked: the path re-check while driving found the footprint colliding ahead (FollowPath cancelled).
// TargetSeen: driving to a bin front, that bin's tag was read on the way (planning_master stops the drive, K15).
enum class TrackOutcome : uint8_t {Arrived, Nav2Failed, BackupFailed, PathBlocked, TargetSeen};
enum class CheckStage : uint8_t {Check, Execute};
// NoView (pick): the re-observation had no floor plane or no TF, so the object could not be checked at all. Not
// NotFound: nothing says the object moved (C13, docs/coverage-invalidation-design.md 3).
enum class CheckReason : uint8_t
{
  None, NotInReach, NotFound, ClassUnknown, CannotGrasp, NoView,  // pick
  BinNotSeen, ClassMismatch,                                       // place
};

// Why an object's position is lost (MissionQueries::object_lost): decides where it may lie now, and so which floor
// the camera has to see again (docs/coverage-invalidation-design.md 3).
enum class LostCause : uint8_t
{
  PickNotFound,     // C3: not within pick.match_radius of its record when looked at again before the grasp
  DroppedCarrying,  // G2: the gripper went empty while carrying
  PlaceMissed,      // L5: fell outside the bin
  DroppedAtPlace,   // L6: dropped before the bin
  PutDownFailed,    // L5 / L6 while putting it down on the floor (X1, X4)
};

// Why a frontier goal is not offered again. Kept apart: forgetting floor (object_lost) clears the visited goals
// near it, so the forgotten floor can be looked at again; unreachable goals stay out.
enum class FrontierSkip : uint8_t
{
  Unreachable,  // P4: no path to it
  Visited,      // K4: driven there; the scan from there may not see the frontier (behind a corner)
};

struct Event
{
  EventType type{EventType::Error};
  Module module{Module::None};
  uint64_t request_id{0};       // must match MissionContext::request_id, else the event is dropped
  int32_t object_id{-1};        // search F11: the unclear object; pick/place: the object handled
  FaultCode fault;              // "" when none
  bool success{false};
  // plan / track
  bool path_found{false};
  bool footprint_ok{true};
  uint16_t nav2_error{0};
  // plan: not planned, a recorded floor object lies within the turning circle, there is no room ahead and the held
  // object may be put down: put it down behind first (X4, turn_clearance.hpp)
  bool put_down{false};
  TrackOutcome track{TrackOutcome::Arrived};
  // pick / place
  CheckStage stage{CheckStage::Check};
  CheckReason reason{CheckReason::None};
  std::string detail;
};

// Modules report back through this callback; planning_master turns it into a state machine event.
using EventSink = std::function<void(const Event &)>;

}  // namespace logicat_mission
