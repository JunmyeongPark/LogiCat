// Room to turn before a plan (docs/mission-flow.md "회전 여유").
//
// Turning on the spot, the footprint's rear corners swing out to hypot(0.21, 0.158) = 0.263 m from base_link,
// and almost as far when the robot turns while it starts to drive. Floor objects are lower than the LiDAR: the
// collision monitor does not see them and MPPI checks the centre only (nav2.yaml), and the planner's footprint
// check starts 0.10 m along the path. So the turn at the start of a path swept a recorded object lying within that
// circle (docs/sm-scenario-random.md finding 4). Before a plan the robot first drives straight until no recorded
// object lies within `radius`:
//   1. forward, when the way ahead is free (the object lies behind or beside);
//   2. else, holding an object that may be put down: back up, turn around, put it down there (on the way it came)
//      and back away from it (X4; the state machine allows it once per object);
//   3. else backward: the way it came is clean;
//   4. else nothing (plan as before, and say so).
// Straight moves are checked on the SLAM map (walls, boxes) and against the recorded objects.
// Pure logic without ROS, unit tested in test/test_turn_clearance.cpp.
#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "logicat_mission/state/mission_types.hpp"

namespace logicat_mission
{

struct TurnClearanceParams
{
  double radius{0.33};          // m from base_link: footprint corner 0.263 + object 0.05 + margin 0.02
  double footprint_back{0.21};  // nav2.yaml footprint about base_link
  double footprint_front{0.10};
  double footprint_half_width{0.158};
  double object_radius{0.05};   // target_planner.obstacle_radius
  double extra{0.03};           // m driven beyond the shortest straight move
  double max_forward{0.40};
  double max_backward{0.50};
  double drop_ahead{0.16};      // place.floor_x: put-down point ahead of base_link after turning around
  double retreat{0.20};         // path_tracker.retreat_distance: backed up after the put-down (X2, X5)
  double step{0.02};            // m between checked poses
  // put_down_last: backing up is tried before putting the held object down (user 2026-12-13: the put-down is the
  // last resort, not the first answer to a blocked turn)
  bool put_down_last{false};
  // count_target: the target straight ahead counts too (it is not skipped as "the robot drives at it"): close to it,
  // the robot backs away before any turn (user 2026-12-13: back up, turn, then forward; never turn beside an object)
  bool count_target{false};
  // straight_if_shorter: out of the rotate padding, back straight when that is shorter than backing along the way it
  // came (user 2026-12-13: 0.43 m back along the path after a bin tag look, too much)
  bool straight_if_shorter{false};
};

struct ClearanceObject
{
  int32_t id{-1};
  double x{0.0};
  double y{0.0};
};

enum class ClearMove : uint8_t {None, Forward, Backward, PutDown, Blocked};

struct TurnClearance
{
  ClearMove move{ClearMove::None};
  double distance{0.0};         // m to drive straight first (PutDown: to back up before turning around)
  int32_t object_id{-1};        // nearest counted object within the turning circle
  double object_distance{0.0};  // its distance from base_link [m]
};

// The footprint at this pose stays off walls and boxes on the map.
using PoseFree = std::function<bool(const Pose2D &)>;

// What to do before planning from `robot`. `objects`: recorded floor objects (not the held one). `target_id`:
// the object the next task drives to; it does not count while it lies straight ahead (the robot drives at it).
// `may_put_down`: holding an object that may be put down to make room (X4).
TurnClearance turn_clearance(
  const Pose2D & robot, const std::vector<ClearanceObject> & objects, int32_t target_id, bool may_put_down,
  const PoseFree & free, const TurnClearanceParams & p = TurnClearanceParams());

// Before a put-down behind (X1, X4: turn around, put the held object down drop_ahead ahead, back up retreat): how
// far to back up first so that the turn there, and the next turn after the retreat, keep every object (and the
// put-down one) outside the turning circle. 0 when it is fine where the robot stands; nothing when no backing up
// up to max_backward does it.
std::optional<double> put_down_backup(
  const Pose2D & robot, const std::vector<ClearanceObject> & objects, const PoseFree & free,
  const TurnClearanceParams & p = TurnClearanceParams());

const char * clear_move_name(ClearMove m);

// Room to turn on the map (docs/mission-flow.md "회전 여유", 2026-12-07): the robot stands against a wall or a box
// and cannot turn around where it stands, so every path's first turn sweeps it (the plan is refused at its start,
// frontier after frontier, P4; E5 only spins). The shortest straight move to where it can turn half a turn either
// way with the recorded objects outside the turning circle: forward first (up to max_forward), else backward (up to
// max_backward, the way it came), `extra` beyond when that is free too. None when it can turn here; Blocked when
// neither way gets there. object_id / object_distance stay unset.
TurnClearance turn_room_on_map(
  const Pose2D & robot, const std::vector<ClearanceObject> & objects, const PoseFree & free,
  const TurnClearanceParams & p = TurnClearanceParams());

// Turn on the spot by half a turn either way without touching walls or boxes (Nav2 Spin tries left, then right).
bool can_turn_around(const Pose2D & r, const PoseFree & free);

// Room for an approach (docs/sm-scenario-random.md, p3_hidden): heading from which to drive at an object at
// (ox, oy), the footprint facing it off walls and boxes at every distance from `near` (the pick pose, reach_x) to
// `far` (where the planner's path ends, reach_x + approach_lead). `wanted` first, then wanted +-step, +-2 step, ...
// up to +-max_turn; nothing when none fits. In a corner only a narrow fan fits (p3_hidden bottle: 120..135 deg),
// which the approach variants (30 deg apart) hit only by chance.
std::optional<double> approach_heading(
  double ox, double oy, double wanted, double near, double far, const PoseFree & free, double max_turn,
  double step = 5.0 * M_PI / 180.0, double sample = 0.02);

// The footprint at `r` overlaps the object (its radius included).
bool footprint_touches(const Pose2D & r, const ClearanceObject & o, const TurnClearanceParams & p = TurnClearanceParams());

// `free` (walls, boxes) and no recorded object other than `skip_id` under the footprint: the check of an approach
// heading (approach_heading), so the chosen heading keeps off the other floor objects too (2026-12-07).
PoseFree free_of_objects(
  PoseFree free, std::vector<ClearanceObject> objects, int32_t skip_id,
  const TurnClearanceParams & p = TurnClearanceParams());

// Room to turn at a goal (2026-12-07): the robot turns on the spot to the goal heading after arriving (viewpoint,
// frontier, bin front, home), which sweeps a recorded object within the turning circle. The goal moved along its
// heading so no object lies within the circle, by the rule before a plan (turn_clearance: forward first, then
// backward; p.max_forward 0 = backward only): the goal itself when nothing lies within; nothing when no move fits.
std::optional<Pose2D> goal_room_to_turn(
  const Pose2D & goal, const std::vector<ClearanceObject> & objects, const PoseFree & free,
  const TurnClearanceParams & p = TurnClearanceParams());

// Straight approach (z11, docs/sm-scenario-random.md): in a tight pocket the planner's short path to an object or a
// bin bends, and a pose in the middle sweeps a wall or a box. Instead: turn on the spot toward the pre-goal (`lead`
// before the goal), drive straight to it, turn to the goal heading, drive straight in. Returns the poses to drive
// (one every p.step on the straight parts, the turns left to the controller); nothing when the line is longer than
// `max_length` or a pose of it, the turns sampled every 10 deg included, touches a wall or a box or runs into a
// recorded object other than `target_id` that it did not touch at the start.
std::optional<std::vector<Pose2D>> straight_approach(
  const Pose2D & robot, const Pose2D & goal, double lead, const std::vector<ClearanceObject> & objects,
  int32_t target_id, const PoseFree & free, const TurnClearanceParams & p = TurnClearanceParams(),
  double max_length = 0.8);

// Back out the way it came (2026-12-09, p3_random seed 9107): right after placing, the robot stands in the pocket in
// front of a bin, between the bin and a wall end, where no straight move gives room to turn. `came` is the path it
// drove in on (forward order, as planned). If the robot is within `near` of its end, returns the poses of that path
// backward (each keeps its forward heading: the robot drives them in reverse) from the end up to the first pose where
// it can turn half a turn with the recorded objects outside the turning circle. Poses overlapping walls or boxes are
// passed only at the start (backing out of an overlap). Nothing when the robot is not at the path's end, a later pose
// overlaps, or no such pose lies within `max_length`.
std::optional<std::vector<Pose2D>> reverse_out(
  const Pose2D & robot, const std::vector<Pose2D> & came, const std::vector<ClearanceObject> & objects,
  const PoseFree & free, const TurnClearanceParams & p = TurnClearanceParams(), double max_length = 1.0,
  double near = 0.15);

}  // namespace logicat_mission
