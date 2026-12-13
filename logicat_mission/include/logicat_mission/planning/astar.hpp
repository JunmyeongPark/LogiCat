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
};

struct AStarResult
{
  bool found{false};
  uint16_t error{plan_error::kNone};
  std::string detail;
  std::vector<Pose2D> poses;   // start .. goal; heading along the path, the last pose has the goal heading
};

AStarResult plan_astar(const ObstacleGrid & grid, const Pose2D & start, const Pose2D & goal,
  const AStarParams & p = AStarParams());

// Path length [m].
double path_length(const std::vector<Pose2D> & poses);

// Boxes move (2026-12-11 rules: a box blocks the way and is soon taken away). Would the way be open without what only
// the LiDAR sees now: A* from `start` to `goal` on a copy of `grid` without its LiDAR layer (map and recorded floor
// objects stay), every pose from `skip_start` along it drive-free there. True: only a box the LiDAR sees blocks it.
bool open_without_lidar(const ObstacleGrid & grid, const Pose2D & start, const Pose2D & goal, double skip_start,
  const AStarParams & p = AStarParams());

}  // namespace logicat_mission
