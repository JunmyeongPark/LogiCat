// astar (pure logic, unit tested): 8-direction A* on the drive grid of ObstacleGrid (plan 5-3). Replaces Nav2
// ComputePathToPose. Error codes are those of nav2_msgs/action/ComputePathToPose so the mission state machine reads
// them as before (START_OCCUPIED 205 -> P6 / D3).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "logicat_mission/planning/obstacle_grid.hpp"
#include "logicat_mission/state/mission_types.hpp"

namespace logicat_mission
{

namespace plan_error
{
constexpr uint16_t kNone = 0;
constexpr uint16_t kStartOutsideMap = 203;
constexpr uint16_t kGoalOutsideMap = 204;
constexpr uint16_t kStartOccupied = 205;   // = kNav2StartOccupied
constexpr uint16_t kGoalOccupied = 206;
constexpr uint16_t kNoValidPath = 208;
constexpr uint16_t kNoMap = 200;
}  // namespace plan_error

struct AStarParams
{
  // Cells within this distance of the start may be inside the drive padding (the robot stands near a wall and drives
  // out); only obstacle cells are refused there. Matches the old footprint_skip_start.
  double start_escape{0.15};
  // Shortcut the 8-direction cell path: each run of cells is replaced by the straight line to the farthest later cell
  // whose line keeps to passable cells (sampled every half cell), then resampled one pose per cell size, so the
  // footprint check and the drive re-check still see every cell. false = the raw staircase (zig-zag on slanted
  // goals: straight and diagonal steps of equal cost interleave).
  bool smooth{true};
  // Keep off walls and objects where there is room (user 2026-12-12: paths hugged the drive padding, so every stop
  // inside the rotate padding backed up to turn and 1-2 cm of tracking error hit the padding). A step onto a cell
  // closer than prefer_clearance to an obstacle costs (1 + clearance_weight * deficit) times its length, deficit
  // = (prefer_clearance - clearance) / (prefer_clearance - drive_padding) in 0..1. The smoothed lines keep at least
  // the clearance of the cells they replace. 0 = off (shortest path along the padding, as before).
  double prefer_clearance{0.0};
  double clearance_weight{3.0};
};

struct AStarResult
{
  bool found{false};
  uint16_t error{plan_error::kNone};
  std::string detail;
  std::vector<Pose2D> poses;   // start .. goal; heading along the path, the last pose has the goal heading
};

// Approach phase (user 2026-12-12): where the straight approach to a target pose starts. Walking back from `goal`
// against its heading in `step`s from `lead_min` to `lead_max`, the first pose on a rotate-free cell (the robot can turn
// there, so the way in and back out is straight and no turn sweeps the target), else the first drive-free one
// (A* can reach it), else lead_min (planning fails as before). lead_max <= lead_min: lead_min.
double approach_lead_for(const ObstacleGrid & grid, const Pose2D & goal, double lead_min, double lead_max,
  double step = 0.03);

AStarResult plan_astar(const ObstacleGrid & grid, const Pose2D & start, const Pose2D & goal,
  const AStarParams & p = AStarParams());

// Path length [m].
double path_length(const std::vector<Pose2D> & poses);

}  // namespace logicat_mission
