// ObstacleGrid (plan 5-2): three layers, LiDAR clearing after clear_passes, two paddings, A* on the drive grid.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include "logicat_mission/planning/astar.hpp"
#include "logicat_mission/planning/obstacle_grid.hpp"

using namespace logicat_mission;

namespace
{

// 2 m x 2 m map at 1 cm, free inside, a 3 cm wall all around.
nav_msgs::msg::OccupancyGrid box_map(double size = 2.0, double res = 0.01)
{
  nav_msgs::msg::OccupancyGrid m;
  m.info.resolution = static_cast<float>(res);
  m.info.width = static_cast<uint32_t>(std::lround(size / res));
  m.info.height = m.info.width;
  m.data.assign(static_cast<size_t>(m.info.width) * m.info.height, 0);
  const int wall = static_cast<int>(std::lround(0.03 / res));
  for (uint32_t y = 0; y < m.info.height; ++y) {
    for (uint32_t x = 0; x < m.info.width; ++x) {
      if (static_cast<int>(x) < wall || static_cast<int>(y) < wall ||
        static_cast<int>(x) >= static_cast<int>(m.info.width) - wall ||
        static_cast<int>(y) >= static_cast<int>(m.info.height) - wall)
      {
        m.data[y * m.info.width + x] = 100;
      }
    }
  }
  return m;
}

void add_wall(nav_msgs::msg::OccupancyGrid & m, double x0, double y0, double x1, double y1)
{
  const double r = m.info.resolution;
  for (int y = static_cast<int>(y0 / r); y < static_cast<int>(y1 / r); ++y) {
    for (int x = static_cast<int>(x0 / r); x < static_cast<int>(x1 / r); ++x) {
      m.data[static_cast<size_t>(y) * m.info.width + x] = 100;
    }
  }
}

// One beam straight ahead (+x) of length r from (x, y).
void beam(ObstacleGrid & g, double x, double y, float r)
{
  g.add_scan(Pose2D{x, y, 0.0}, 0.0, 0.0, {r}, 0.05, 3.5);
}

}  // namespace

TEST(ObstacleGrid, MapLayerResampledAndPadded)
{
  ObstacleGrid g;
  g.set_map(box_map());
  g.update();
  ASSERT_TRUE(g.has_map());
  EXPECT_EQ(g.width(), 67);   // 2 m / 3 cm, rounded up
  EXPECT_TRUE(g.lethal(0.01, 1.0));          // wall
  EXPECT_TRUE(g.drive_free(1.0, 1.0));       // centre
  EXPECT_TRUE(g.rotate_free(1.0, 1.0));
  // 0.24 m from the wall's inner face: outside the drive padding (0.19), inside the rotate padding (0.28)
  EXPECT_TRUE(g.drive_free(0.27, 1.0));
  EXPECT_FALSE(g.rotate_free(0.27, 1.0));
  // 0.12 m from the wall: inside the drive padding, not an obstacle
  EXPECT_FALSE(g.drive_free(0.15, 1.0));
  EXPECT_FALSE(g.lethal(0.15, 1.0));
}

TEST(ObstacleGrid, PaddingsAreParameters)
{
  GridParams p;
  p.drive_padding = 0.10;
  p.rotate_padding = 0.15;
  ObstacleGrid g(p);
  g.set_map(box_map());
  g.update();
  EXPECT_TRUE(g.drive_free(0.15, 1.0));
  EXPECT_TRUE(g.rotate_free(0.20, 1.0));
}

TEST(ObstacleGrid, LidarMarksAndClearsAfterThreePasses)
{
  ObstacleGrid g;
  g.set_map(box_map());
  beam(g, 0.5, 1.0, 0.5f);      // hit at (1.0, 1.0): a box the saved map does not have
  g.update();
  EXPECT_TRUE(g.lethal(1.0, 1.0));
  EXPECT_FALSE(g.drive_free(1.1, 1.0));
  // The box is gone: beams now pass through that cell to the far wall.
  for (int pass = 1; pass <= 3; ++pass) {
    beam(g, 0.5, 1.0, 1.45f);
    g.update();
    EXPECT_EQ(g.lethal(1.0, 1.0), pass < 3) << "after " << pass << " passes";
  }
}

TEST(ObstacleGrid, HitResetsThePassCount)
{
  ObstacleGrid g;
  g.set_map(box_map());
  beam(g, 0.5, 1.0, 0.5f);
  beam(g, 0.5, 1.0, 1.45f);
  beam(g, 0.5, 1.0, 1.45f);
  beam(g, 0.5, 1.0, 0.5f);      // seen again before the third pass
  beam(g, 0.5, 1.0, 1.45f);
  beam(g, 0.5, 1.0, 1.45f);
  g.update();
  EXPECT_TRUE(g.lethal(1.0, 1.0));
}

TEST(ObstacleGrid, LongOrInvalidBeamsClearButMarkNothing)
{
  ObstacleGrid g;
  g.set_map(box_map());
  beam(g, 0.5, 1.0, 0.5f);
  for (int i = 0; i < 3; ++i) {
    g.add_scan(Pose2D{0.5, 1.0, 0.0}, 0.0, 0.0, {std::numeric_limits<float>::infinity()}, 0.05, 3.5);
  }
  g.update();
  EXPECT_FALSE(g.lethal(1.0, 1.0));
  g.add_scan(Pose2D{0.5, 1.0, 0.0}, 0.0, 0.0, {std::nanf("")}, 0.05, 3.5);   // NaN: ignored
  g.update();
  EXPECT_FALSE(g.lethal(1.0, 1.0));
}

TEST(ObstacleGrid, CameraLayerObjects)
{
  ObstacleGrid g;
  g.set_map(box_map());
  g.set_objects({{1.0, 1.0}});
  g.update();
  EXPECT_TRUE(g.lethal(1.0, 1.0));
  EXPECT_FALSE(g.drive_free(1.2, 1.0));      // 0.2 m from the centre, 0.15 from the disc edge
  EXPECT_TRUE(g.drive_free(1.3, 1.0));
  g.set_objects({});                         // picked (or the target): gone
  g.update();
  EXPECT_TRUE(g.drive_free(1.0, 1.0));
}

TEST(ObstacleGrid, FirstBlocked)
{
  ObstacleGrid g;
  g.set_map(box_map());
  g.set_objects({{1.0, 1.0}});
  g.update();
  std::vector<Pose2D> path;
  for (int i = 0; i <= 10; ++i) {
    path.push_back(Pose2D{0.5 + 0.1 * i, 1.0, 0.0});
  }
  const auto b = g.first_blocked(path);
  ASSERT_TRUE(b.has_value());
  EXPECT_EQ(*b, 3u);    // x 0.8: 0.2 m from the object, inside its padding
  EXPECT_FALSE(g.first_blocked(path, 8).has_value());
}

TEST(AStar, StraightLineInTheOpen)
{
  ObstacleGrid g;
  g.set_map(box_map());
  g.update();
  const auto r = plan_astar(g, Pose2D{0.5, 1.0, 0.0}, Pose2D{1.5, 1.0, 0.5});
  ASSERT_TRUE(r.found) << r.detail;
  EXPECT_NEAR(path_length(r.poses), 1.0, 0.05);
  EXPECT_DOUBLE_EQ(r.poses.front().x, 0.5);
  EXPECT_DOUBLE_EQ(r.poses.back().x, 1.5);
  EXPECT_DOUBLE_EQ(r.poses.back().yaw, 0.5);    // the goal heading
  // heading along the path (the start is not a cell centre, so the first step may lean by half a cell)
  EXPECT_NEAR(r.poses.front().yaw, 0.0, 0.25);
}

TEST(AStar, AroundAWallKeepingThePadding)
{
  auto m = box_map();
  add_wall(m, 0.98, 0.0, 1.02, 1.4);   // wall from the bottom up to y 1.4
  ObstacleGrid g;
  g.set_map(m);
  g.update();
  const auto r = plan_astar(g, Pose2D{0.5, 0.5, 0.0}, Pose2D{1.5, 0.5, 0.0});
  ASSERT_TRUE(r.found) << r.detail;
  double top = 0.0;
  for (const auto & q : r.poses) {
    top = std::max(top, q.y);
    if (&q != &r.poses.front()) {
      EXPECT_TRUE(g.drive_free(q.x, q.y)) << q.x << ", " << q.y;
    }
  }
  EXPECT_GT(top, 1.4 + 0.19 - 0.03);   // over the wall end with the drive padding
  // 8 directions only: every step is axis-aligned or diagonal (one cell)
  for (size_t i = 2; i + 1 < r.poses.size(); ++i) {
    const double a = std::atan2(r.poses[i].y - r.poses[i - 1].y, r.poses[i].x - r.poses[i - 1].x);
    const double k = a / (M_PI / 4);
    EXPECT_NEAR(k, std::round(k), 1e-6);
  }
}

TEST(AStar, Errors)
{
  auto m = box_map();
  add_wall(m, 0.98, 0.0, 1.02, 2.0);   // wall across the whole map
  ObstacleGrid g;
  g.set_map(m);
  g.update();
  EXPECT_EQ(plan_astar(g, Pose2D{0.5, 1.0, 0.0}, Pose2D{1.5, 1.0, 0.0}).error, plan_error::kNoValidPath);
  EXPECT_EQ(plan_astar(g, Pose2D{1.0, 1.0, 0.0}, Pose2D{0.5, 1.0, 0.0}).error, plan_error::kStartOccupied);
  EXPECT_EQ(plan_astar(g, Pose2D{0.5, 1.0, 0.0}, Pose2D{0.9, 1.0, 0.0}).error, plan_error::kGoalOccupied);
  EXPECT_EQ(plan_astar(g, Pose2D{-1.0, 1.0, 0.0}, Pose2D{0.5, 1.0, 0.0}).error, plan_error::kStartOutsideMap);
  ObstacleGrid empty;
  EXPECT_EQ(plan_astar(empty, Pose2D{}, Pose2D{}).error, plan_error::kNoMap);
}

TEST(AStar, StartInsideThePaddingDrivesOut)
{
  ObstacleGrid g;
  g.set_map(box_map());
  g.update();
  // 0.10 m from the wall: inside the drive padding but not on an obstacle
  const auto r = plan_astar(g, Pose2D{0.13, 1.0, 0.0}, Pose2D{1.0, 1.0, 0.0});
  ASSERT_TRUE(r.found) << r.detail;
}

TEST(ObstacleGrid, FootprintCheckWithoutPadding)
{
  ObstacleGrid g;
  g.set_map(box_map());
  g.set_objects({{1.0, 1.0}});
  g.update();
  // Body x -0.21..0.10, y +-0.158 at (0.80, 1.0) facing +x: the front edge 0.15 m from the object centre
  const Pose2D p{0.80, 1.0, 0.0};
  EXPECT_FALSE(g.drive_free(p.x, p.y));                                // inside the drive padding
  EXPECT_TRUE(g.footprint_clear(p, 0.21, 0.10, 0.158, 0.0, true));     // but the body covers no obstacle cell
  EXPECT_FALSE(g.footprint_clear(Pose2D{0.92, 1.0, 0.0}, 0.21, 0.10, 0.158, 0.0, true));   // body over the object
  EXPECT_TRUE(g.footprint_clear(Pose2D{0.92, 1.0, 0.0}, 0.21, 0.10, 0.158, 0.0, false));   // objects left out
  EXPECT_FALSE(g.footprint_clear(Pose2D{0.10, 1.0, 0.0}, 0.21, 0.10, 0.158, 0.0, false));  // body over the wall
}

// ---- backing up (real robot 2026-12-10: three backward moves hit a wall, the LiDAR barely sees behind) ----

TEST(ObstacleGrid, RearRoomStopsBeforeAWallBehind)
{
  ObstacleGrid g;
  auto m = box_map();
  add_wall(m, 0.30, 0.0, 0.33, 2.0);   // a wall from x 0.30 to 0.33
  g.set_map(m);
  g.update();
  // Facing +x at x 0.80: the body's back at 0.59, the wall face at 0.33 -> 0.26 m to the wall
  const Pose2D p{0.80, 1.0, 0.0};
  const double room = g.rear_room(p, 0.50, 0.21, 0.158, 0.05, 0.0, false);
  EXPECT_LT(room, 0.26 - 0.05 + 0.03);   // keeps the 5 cm margin (3 cm grid cells)
  EXPECT_GT(room, 0.26 - 0.05 - 0.05);
  EXPECT_DOUBLE_EQ(g.rear_room(p, 0.10, 0.21, 0.158, 0.05, 0.0, false), 0.10);   // short moves stay as asked
  // Facing -x the same spot backs away from that wall toward open floor
  EXPECT_DOUBLE_EQ(g.rear_room(Pose2D{0.80, 1.0, M_PI}, 0.50, 0.21, 0.158, 0.05, 0.0, false), 0.50);
}

TEST(ObstacleGrid, RearRoomZeroWhenAlreadyAtTheWall)
{
  ObstacleGrid g;
  auto m = box_map();
  add_wall(m, 0.30, 0.0, 0.33, 2.0);
  g.set_map(m);
  g.update();
  EXPECT_DOUBLE_EQ(g.rear_room(Pose2D{0.56, 1.0, 0.0}, 0.20, 0.21, 0.158, 0.05, 0.0, false), 0.0);   // 2 cm behind
  EXPECT_FALSE(g.rear_clear(Pose2D{0.56, 1.0, 0.0}, 0.21, 0.158, 0.05, 0.0, false));
}

TEST(ObstacleGrid, RearRoomSeesLidarCellsAndObjects)
{
  ObstacleGrid g;
  g.set_map(box_map());
  g.update();
  // A box seen by the LiDAR earlier (from elsewhere) at x 0.40, and a recorded can at x 1.40
  beam(g, 0.10, 1.0, 0.30f);
  g.set_objects({{1.40, 1.0}});
  g.update();
  EXPECT_LT(g.rear_room(Pose2D{0.80, 1.0, 0.0}, 0.50, 0.21, 0.158, 0.05, 0.0, false), 0.20);   // LiDAR cell
  const Pose2D facing_back{1.00, 1.0, M_PI};   // the can 0.40 m behind, the body's back 0.19 m from it
  EXPECT_LT(g.rear_room(facing_back, 0.50, 0.21, 0.158, 0.05, 0.0, true), 0.20);
  EXPECT_DOUBLE_EQ(g.rear_room(facing_back, 0.50, 0.21, 0.158, 0.05, 0.0, false), 0.50);   // objects left out
}


// Turning on the spot (real robot 2026-12-10: the start turn of a path swept a box beside the robot).
// Rear corners at hypot(0.21, 0.158) = 0.263 m, 143 deg off the heading. A block 0.25 m from the axle at -100 deg
// (right, a little behind): turning left by 150 deg the rear-right corner passes over it (at about 45 deg); the
// other way round (210 deg right) no corner gets there. Neither the start nor the end footprint covers it.
TEST(ObstacleGrid, TurnClearSeesTheSweptCornerAndTheOtherWayRound)
{
  ObstacleGrid g;
  auto m = box_map();
  add_wall(m, 0.94, 0.74, 0.97, 0.77);
  g.set_map(m);
  g.update();
  const Pose2D r{1.0, 1.0, 0.0};
  const double to = 150.0 * M_PI / 180.0;
  EXPECT_TRUE(g.footprint_clear(r, 0.21, 0.10, 0.158, 0.0));
  EXPECT_TRUE(g.footprint_clear(Pose2D{1.0, 1.0, to}, 0.21, 0.10, 0.158, 0.0));
  EXPECT_FALSE(g.turn_clear(r, to, 1, 0.21, 0.10, 0.158, 0.0));    // the shorter way, left
  EXPECT_TRUE(g.turn_clear(r, to, -1, 0.21, 0.10, 0.158, 0.0));    // 210 deg right
  // A short turn right, away from it: clear; the margin reaches it
  EXPECT_TRUE(g.turn_clear(r, -0.5, -1, 0.21, 0.10, 0.158, 0.0));
  // Within 74 deg the other way round sweeps every point the shorter way does (the other rear corner)
  EXPECT_FALSE(g.turn_clear(r, 60.0 * M_PI / 180.0, 1, 0.21, 0.10, 0.158, 0.0));
  EXPECT_FALSE(g.turn_clear(r, 60.0 * M_PI / 180.0, -1, 0.21, 0.10, 0.158, 0.0));
}

// Recorded floor objects alone (fake world 2026-12-11, p3_random seed 1: a plan-anyway start turn pushed a bottle).
// The object disc (0.05 m) around (0.96, 0.75), 0.25 m from the axle at -99 deg: the rear-right corner passes it turning
// left by 150 deg; turning 210 deg right only the sides come round to it (0.16 m). Walls do not count here.
TEST(ObstacleGrid, TurnSweepsObjectSeesOnlyTheCameraLayer)
{
  ObstacleGrid g;
  auto m = box_map();
  add_wall(m, 1.25, 0.90, 1.28, 1.10);   // a wall 0.25 m ahead: swept either way, not an object
  g.set_map(m);
  g.set_objects({{0.96, 0.75}});
  g.update();
  const Pose2D r{1.0, 1.0, 0.0};
  const double to = 150.0 * M_PI / 180.0;
  EXPECT_FALSE(g.footprint_on_object(r, 0.21, 0.10, 0.158, 0.0));
  EXPECT_TRUE(g.turn_sweeps_object(r, to, 1, 0.21, 0.10, 0.158, 0.0));
  EXPECT_FALSE(g.turn_sweeps_object(r, to, -1, 0.21, 0.10, 0.158, 0.0));
  EXPECT_FALSE(g.turn_clear(r, to, -1, 0.21, 0.10, 0.158, 0.0));          // the wall: turn_clear's
  // Standing on it: the footprint covers it already
  EXPECT_TRUE(g.footprint_on_object(Pose2D{0.96, 0.90, 0.0}, 0.21, 0.10, 0.158, 0.0));
  // No objects, no map: nothing swept
  g.set_objects({});
  g.update();
  EXPECT_FALSE(g.turn_sweeps_object(r, to, 1, 0.21, 0.10, 0.158, 0.0));
  EXPECT_FALSE(ObstacleGrid().turn_sweeps_object(r, to, 1, 0.21, 0.10, 0.158, 0.0));
}

TEST(ObstacleGrid, TurnClearSeesLidarCellsNotObjectsUnlessAsked)
{
  ObstacleGrid g;
  g.set_map(box_map());
  g.set_objects({{0.96, 0.75}});
  g.update();
  const Pose2D r{1.0, 1.0, 0.0};
  const double to = 150.0 * M_PI / 180.0;
  EXPECT_TRUE(g.turn_clear(r, to, 1, 0.21, 0.10, 0.158, 0.0));          // camera layer: turn_clearance's
  EXPECT_FALSE(g.turn_clear(r, to, 1, 0.21, 0.10, 0.158, 0.0, true));
  beam(g, 0.50, 0.755, 0.455f);                                        // a LiDAR hit at (0.955, 0.755)
  g.set_objects({});
  g.update();
  EXPECT_FALSE(g.turn_clear(r, to, 1, 0.21, 0.10, 0.158, 0.0));
  EXPECT_TRUE(ObstacleGrid().turn_clear(r, to, 1, 0.21, 0.10, 0.158, 0.0));   // no map: nothing to check
}

// ---- Boxes move (2026-12-11 mission rules): the map is never changed, a box of the map that is gone stops counting
// once the LiDAR sees through it, a box that is (back) there counts again; walls never stop counting.

namespace
{

// The box map plus a standing 21 x 7 cm box at x 0.95-1.02, y 0.90-1.11 and a 0.45 m inner wall touching the fence.
nav_msgs::msg::OccupancyGrid maze_with_box()
{
  auto m = box_map();
  add_wall(m, 0.95, 0.90, 1.02, 1.11);   // the box, as SLAM saw it when the map was made
  add_wall(m, 1.50, 0.00, 1.53, 0.45);   // inner wall from the south fence
  return m;
}

// `times` scans from (0.3, 1.0) facing +x, beams every 0.3 deg from a0 to a1 [rad], nothing hit (the box is gone).
void sweep(ObstacleGrid & g, int times, double a0 = -0.25, double a1 = 0.25)
{
  const double step = 0.3 * M_PI / 180.0;
  std::vector<float> r(static_cast<size_t>((a1 - a0) / step) + 1, std::numeric_limits<float>::infinity());
  for (int t = 0; t < times; ++t) {
    g.add_scan(Pose2D{0.3, 1.0, 0.0}, a0, step, r, 0.05, 3.5);
  }
}

}  // namespace

TEST(ObstacleGrid, MapBoxSeenThroughStopsCountingAfterPasses)
{
  ObstacleGrid g;
  g.set_map(maze_with_box());
  g.update();
  EXPECT_TRUE(g.lethal(0.985, 1.0));
  sweep(g, 4);   // 4 scans: not yet (map_clear_passes 5), however many beams of a scan went through a cell
  g.update();
  EXPECT_TRUE(g.lethal(0.985, 1.0));
  EXPECT_EQ(g.map_cleared_cells(), 0u);
  sweep(g, 1);
  g.update();
  EXPECT_FALSE(g.lethal(0.985, 1.0));
  EXPECT_FALSE(g.lethal(0.985, 0.92));
  EXPECT_TRUE(g.drive_free(0.985, 1.0));     // no padding left either
  EXPECT_GT(g.map_cleared_cells(), 0u);
  EXPECT_TRUE(g.lethal(0.01, 1.0));          // the fence still counts
}

TEST(ObstacleGrid, MapBoxOnlyWhereTheBeamsWent)
{
  ObstacleGrid g;
  g.set_map(maze_with_box());
  sweep(g, 5, 0.08, 0.25);   // only the north end of the box was seen through
  g.update();
  EXPECT_FALSE(g.lethal(0.985, 1.08));
  EXPECT_TRUE(g.lethal(0.985, 0.93));        // the rest was not looked at: still an obstacle
}

TEST(ObstacleGrid, MapBoxBackCountsAgain)
{
  ObstacleGrid g;
  g.set_map(maze_with_box());
  sweep(g, 5);
  g.update();
  ASSERT_FALSE(g.lethal(0.985, 1.0));
  beam(g, 0.5, 1.0, 0.46f);   // a hit on the box cell (x 0.96): it is back
  g.update();
  EXPECT_TRUE(g.lethal(0.96, 1.0));
  EXPECT_FALSE(g.map_cleared_cell(static_cast<int>(0.96 / 0.03), static_cast<int>(1.0 / 0.03)));
}

TEST(ObstacleGrid, WallsAndBoxesTouchingThemAlwaysCount)
{
  auto m = maze_with_box();
  add_wall(m, 0.03, 1.40, 0.10, 1.61);   // a box standing against the west fence: one blob with the fence
  ObstacleGrid g;
  g.set_map(m);
  for (int i = 0; i < 10; ++i) {   // beams "through" the inner wall and the box at the fence (pose error)
    g.add_scan(Pose2D{1.0, 0.2, 0.0}, 0.0, 0.0, {0.9f}, 0.05, 3.5);
    g.add_scan(Pose2D{0.5, 1.5, M_PI}, 0.0, 0.0, {0.47f}, 0.05, 3.5);
  }
  g.update();
  EXPECT_TRUE(g.lethal(1.515, 0.2));
  EXPECT_TRUE(g.lethal(0.06, 1.5));
  EXPECT_EQ(g.map_cleared_cells(), 0u);
}

TEST(ObstacleGrid, MapClearingCanBeTurnedOff)
{
  GridParams p;
  p.map_movable_max = 0.0;
  ObstacleGrid g(p);
  g.set_map(maze_with_box());
  sweep(g, 10);
  g.update();
  EXPECT_TRUE(g.lethal(0.985, 1.0));
  p.map_clear_passes = 0;
  p.map_movable_max = 0.35;
  ObstacleGrid h(p);
  h.set_map(maze_with_box());
  sweep(h, 10);
  h.update();
  EXPECT_TRUE(h.lethal(0.985, 1.0));
}

TEST(ObstacleGrid, SameMapAgainKeepsWhatTheLidarSaw)
{
  ObstacleGrid g;
  g.set_map(maze_with_box());
  sweep(g, 5);
  g.set_map(maze_with_box());   // map_server latched copy again
  g.update();
  EXPECT_FALSE(g.lethal(0.985, 1.0));
}

TEST(ObstacleGrid, LiveValueForOtherGrids)
{
  ObstacleGrid g;
  g.set_map(maze_with_box());
  beam(g, 0.5, 0.5, 0.5f);      // a new box at (1.0, 0.5)
  sweep(g, 5);      // the map box is gone
  g.update();
  EXPECT_EQ(g.live_value(1.0, 0.5, 0.025), 100);
  EXPECT_EQ(g.live_value(0.985, 1.0, 0.025), 0);
  EXPECT_EQ(g.live_value(0.01, 1.0, 0.025), -128);   // fence: the map value
  EXPECT_EQ(g.live_value(0.6, 1.5, 0.025), -128);    // free floor: the map value
}

// A box in the way, soon taken away (2026-12-11): the planner waits when only what the LiDAR sees blocks the way.
TEST(AStar, OpenWithoutLidarOnlyWhenTheLidarAloneBlocks)
{
  auto m = box_map();
  add_wall(m, 0.0, 0.97, 0.70, 1.03);   // a wall across y = 1 with a 0.6 m gap at x 0.7-1.3
  add_wall(m, 1.30, 0.97, 2.0, 1.03);
  ObstacleGrid g;
  g.set_map(m);
  g.update();
  const Pose2D from{1.0, 0.4, M_PI / 2};
  const Pose2D to{1.0, 1.6, M_PI / 2};
  ASSERT_TRUE(plan_astar(g, from, to).found);
  EXPECT_FALSE(open_without_lidar(g, from, to, 0.10));   // nothing only the LiDAR sees
  for (double x = 0.70; x <= 1.30; x += 0.01) {          // a box (and its neighbour) across the gap
    g.add_scan(Pose2D{x, 0.5, M_PI / 2}, 0.0, 0.0, {0.5f}, 0.05, 3.5);
  }
  g.update();
  EXPECT_FALSE(plan_astar(g, from, to).found);
  EXPECT_TRUE(open_without_lidar(g, from, to, 0.10));    // the map leaves the gap: wait for the box to go
  EXPECT_GT(g.lidar_cells(), 0u);                        // the grid itself is not changed
  EXPECT_FALSE(plan_astar(g, from, to).found);
}

TEST(AStar, NotOpenWithoutLidarWhenTheMapBlocks)
{
  auto m = box_map();
  add_wall(m, 0.0, 0.97, 2.0, 1.03);   // a wall all across
  ObstacleGrid g;
  g.set_map(m);
  beam(g, 0.5, 0.5, 0.5f);             // and something the LiDAR sees elsewhere
  g.update();
  EXPECT_FALSE(open_without_lidar(g, Pose2D{1.0, 0.4, M_PI / 2}, Pose2D{1.0, 1.6, M_PI / 2}, 0.10));
}

// Held at a box (2026-12-11): a LiDAR cell by the body that is not the wall seen a cell off.
TEST(ObstacleGrid, LidarOnlyNearSeesBoxesNotWalls)
{
  ObstacleGrid g;
  g.set_map(box_map());
  const Pose2D r{1.0, 1.0, 0.0};
  g.update();
  EXPECT_FALSE(g.lidar_only_near(r, 0.21, 0.10, 0.158, 0.08));
  beam(g, 0.5, 1.0, 0.65f);   // a box 0.05 m in front of the body (front at 1.10)
  g.update();
  EXPECT_TRUE(g.lidar_only_near(r, 0.21, 0.10, 0.158, 0.08));
  EXPECT_FALSE(g.lidar_only_near(r, 0.21, 0.10, 0.158, 0.02));   // 5 cm off: outside a 2 cm margin
  ObstacleGrid w;
  w.set_map(box_map());
  beam(w, 0.5, 1.0, 1.445f);  // the east wall's face, a cell off the map wall
  w.update();
  EXPECT_FALSE(w.lidar_only_near(Pose2D{1.84, 1.0, 0.0}, 0.21, 0.10, 0.158, 0.08));
}
