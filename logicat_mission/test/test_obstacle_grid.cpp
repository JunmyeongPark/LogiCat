// ObstacleGrid (plan 5-2): three layers, LiDAR clearing after clear_passes, two paddings, A* on the drive grid.
#include <gtest/gtest.h>

#include <cmath>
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

// user 2026-12-13: what the LiDAR saw for long stays (a pose jitter must not open a bin front)
TEST(ObstacleGrid, LongSeenLidarCellStays)
{
  GridParams p;
  p.persist_hits = 5;
  ObstacleGrid g(p);
  g.set_map(box_map());
  for (int i = 0; i < 4; ++i) {
    beam(g, 0.5, 1.0, 0.5f);
  }
  for (int pass = 0; pass < 3; ++pass) {
    beam(g, 0.5, 1.0, 1.45f);
  }
  g.update();
  EXPECT_FALSE(g.lethal(1.0, 1.0));   // 4 hits: cleared as before
  for (int i = 0; i < 5; ++i) {
    beam(g, 0.5, 1.0, 0.5f);
  }
  for (int pass = 0; pass < 20; ++pass) {
    beam(g, 0.5, 1.0, 1.45f);
  }
  g.update();
  EXPECT_TRUE(g.lethal(1.0, 1.0));    // 9 hits >= 5: kept
}

TEST(ObstacleGrid, FarLidarHitsDoNotStay)
{
  GridParams p;
  p.persist_hits = 5;
  p.persist_range = 0.3;   // the hit at 0.5 m is beyond it
  ObstacleGrid g(p);
  g.set_map(box_map());
  for (int i = 0; i < 20; ++i) {
    beam(g, 0.5, 1.0, 0.5f);
  }
  g.update();
  EXPECT_TRUE(g.lethal(1.0, 1.0));    // marked as before
  for (int pass = 0; pass < 3; ++pass) {
    beam(g, 0.5, 1.0, 1.45f);
  }
  g.update();
  EXPECT_FALSE(g.lethal(1.0, 1.0));   // but cleared: far hits never stay
}

// user 2026-12-13: the target the LiDAR sees (a standing bottle) is no obstacle to its own approach
TEST(ObstacleGrid, LidarIgnoreAroundTheTarget)
{
  ObstacleGrid g;
  g.set_map(box_map());
  beam(g, 0.5, 1.0, 0.5f);      // LiDAR hit at (1.0, 1.0)
  g.update();
  EXPECT_TRUE(g.lethal(1.0, 1.0));
  g.set_lidar_ignore({{1.0, 1.0}}, 0.08);
  g.update();
  EXPECT_FALSE(g.lethal(1.0, 1.0));
  EXPECT_TRUE(g.drive_free(1.0, 1.0));
}

TEST(ObstacleGrid, LidarPointsNearAndHits)
{
  ObstacleGrid g;
  g.set_map(box_map());
  beam(g, 0.5, 1.0, 0.5f);
  EXPECT_EQ(g.lidar_points_near(1.0, 1.0, 0.05).size(), 1u);
  EXPECT_TRUE(g.lidar_points_near(1.0, 1.0, 0.05, 2).empty());   // hit once only
  beam(g, 0.5, 1.0, 0.5f);
  EXPECT_EQ(g.lidar_points_near(1.0, 1.0, 0.05, 2).size(), 1u);
  EXPECT_TRUE(g.lidar_points_near(0.3, 0.3, 0.05).empty());
}

TEST(ObstacleGrid, SmallLidarBlobsNotWalls)
{
  ObstacleGrid g;
  g.set_map(box_map());
  beam(g, 0.5, 1.0, 0.5f);      // one small thing in the open at (1.0, 1.0)
  beam(g, 0.5, 1.0, 1.45f);     // and the far wall (hit near the map wall: not a blob)
  const auto blobs = g.small_lidar_blobs(0.12, 1, 0.06);
  ASSERT_EQ(blobs.size(), 1u);
  EXPECT_NEAR(blobs[0].first, 1.0, 0.05);
  EXPECT_NEAR(blobs[0].second, 1.0, 0.05);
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
  AStarParams raw;
  raw.smooth = false;   // the 8-direction staircase itself
  const auto r = plan_astar(g, Pose2D{0.5, 0.5, 0.0}, Pose2D{1.5, 0.5, 0.0}, raw);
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

// Smoothed (default): a slanted goal in the open is one straight line, not a straight/diagonal staircase.
TEST(AStar, SmoothSlantedGoalIsAStraightLine)
{
  ObstacleGrid g;
  g.set_map(box_map());
  g.update();
  const Pose2D s{0.4, 0.5, 0.0}, e{1.6, 0.95, 0.0};   // about 20 deg
  const auto r = plan_astar(g, s, e);
  ASSERT_TRUE(r.found) << r.detail;
  const double len = std::hypot(e.x - s.x, e.y - s.y);
  EXPECT_NEAR(path_length(r.poses), len, 0.01);
  for (const auto & q : r.poses) {   // distance from the start-goal line
    EXPECT_LT(std::abs((e.x - s.x) * (q.y - s.y) - (e.y - s.y) * (q.x - s.x)) / len, 0.02) << q.x << ", " << q.y;
  }
  AStarParams raw;
  raw.smooth = false;
  EXPECT_GT(path_length(plan_astar(g, s, e, raw).poses), path_length(r.poses) + 0.02);   // the staircase is longer
}

// Smoothed around a wall end: every pose still on a drive-free cell, no gap longer than one cell (the footprint check
// and the drive re-check look at the poses), far fewer heading changes than the staircase.
TEST(AStar, SmoothAroundAWallKeepsThePaddingAndDensity)
{
  auto m = box_map();
  add_wall(m, 0.98, 0.0, 1.02, 1.4);
  ObstacleGrid g;
  g.set_map(m);
  g.update();
  const auto r = plan_astar(g, Pose2D{0.5, 0.5, 0.0}, Pose2D{1.5, 0.5, 0.0});
  ASSERT_TRUE(r.found) << r.detail;
  const auto turns = [](const std::vector<Pose2D> & p) {
      int n = 0;
      for (size_t i = 1; i + 1 < p.size(); ++i) {
        n += std::abs(std::remainder(p[i].yaw - p[i - 1].yaw, 2 * M_PI)) > 0.05;
      }
      return n;
    };
  for (size_t i = 1; i < r.poses.size(); ++i) {
    EXPECT_TRUE(g.drive_free(r.poses[i].x, r.poses[i].y)) << r.poses[i].x << ", " << r.poses[i].y;
    EXPECT_LE(std::hypot(r.poses[i].x - r.poses[i - 1].x, r.poses[i].y - r.poses[i - 1].y), g.resolution() + 1e-9);
  }
  AStarParams raw;
  raw.smooth = false;
  const auto st = plan_astar(g, Pose2D{0.5, 0.5, 0.0}, Pose2D{1.5, 0.5, 0.0}, raw);
  EXPECT_LT(path_length(r.poses), path_length(st.poses));
  EXPECT_LE(turns(r.poses), 6);
  EXPECT_LT(turns(r.poses), turns(st.poses));
}

// Smoothed among random boxes, off-centre start and goal poses: every pose past start_escape lies on a drive-free
// cell, as the path re-check (PathPlanner::check) wants. The old cell-to-cell line check let a pose 0.94 m along slip
// into the padding (2026-12-11, sim p3_random seed 1: "path collides with the footprint").
TEST(AStar, SmoothPosesStayOutOfThePadding)
{
  uint32_t seed = 12345;
  const auto rnd = [&seed]() {
      seed = seed * 1664525u + 1013904223u;
      return static_cast<double>(seed >> 8) / static_cast<double>(1u << 24);
    };
  int planned = 0;
  for (int world = 0; world < 40; ++world) {
    auto m = box_map();
    for (int b = 0; b < 5; ++b) {
      const double x = 0.3 + 1.4 * rnd();
      const double y = 0.3 + 1.4 * rnd();
      add_wall(m, x, y, x + 0.05 + 0.15 * rnd(), y + 0.05 + 0.15 * rnd());
    }
    ObstacleGrid g;
    g.set_map(m);
    g.update();
    for (int k = 0; k < 10; ++k) {
      const Pose2D s{0.25 + 1.5 * rnd(), 0.25 + 1.5 * rnd(), 0.0};
      const Pose2D e{0.25 + 1.5 * rnd(), 0.25 + 1.5 * rnd(), 0.0};
      if (!g.drive_free(s.x, s.y)) {
        continue;
      }
      AStarParams p;
      const auto r = plan_astar(g, s, e, p);
      if (!r.found) {
        continue;
      }
      ++planned;
      for (size_t i = 1; i < r.poses.size(); ++i) {
        const auto & q = r.poses[i];
        if (std::hypot(q.x - s.x, q.y - s.y) > p.start_escape + g.resolution()) {
          EXPECT_TRUE(g.drive_free(q.x, q.y)) << "world " << world << " pose " << i << " (" << q.x << ", " << q.y
                                              << ")";
        }
      }
    }
  }
  EXPECT_GT(planned, 100);
}

// prefer_clearance (user 2026-12-12): start and goal 0.20 m from a wall edge (clearance ~0.22, inside 0.28) - the
// default path runs straight along it; with prefer_clearance 0.28 the middle moves off (~0.28 m), every pose drive-free.
TEST(AStar, PreferClearanceMovesOffTheWallWhereThereIsRoom)
{
  auto m = box_map();
  add_wall(m, 0.0, 0.0, 2.0, 0.20);   // thick bottom wall: its edge at y 0.20
  ObstacleGrid g;
  g.set_map(m);
  g.update();
  const Pose2D s{0.40, 0.40, 0.0}, e{1.60, 0.40, 0.0};
  const auto wall_gap = [](const std::vector<Pose2D> & poses) {   // largest distance from the wall edge mid-way
      double top = 0.0;
      for (const auto & q : poses) {
        if (q.x > 0.8 && q.x < 1.2) {
          top = std::max(top, q.y - 0.20);
        }
      }
      return top;
    };
  const auto plain = plan_astar(g, s, e);
  ASSERT_TRUE(plain.found) << plain.detail;
  EXPECT_LT(wall_gap(plain.poses), 0.22);
  AStarParams p;
  p.prefer_clearance = 0.28;
  const auto kept = plan_astar(g, s, e, p);
  ASSERT_TRUE(kept.found) << kept.detail;
  EXPECT_GE(wall_gap(kept.poses), 0.26);
  for (size_t i = 1; i < kept.poses.size(); ++i) {
    EXPECT_TRUE(g.drive_free(kept.poses[i].x, kept.poses[i].y)) << kept.poses[i].x << ", " << kept.poses[i].y;
  }
  EXPECT_LT(path_length(kept.poses), path_length(plain.poses) + 0.25);   // a small detour, not a long way round
}

// A corridor narrower than 2 x prefer_clearance is still taken (the cost only prefers, it never forbids).
TEST(AStar, PreferClearanceStillPassesANarrowGap)
{
  auto m = box_map();
  add_wall(m, 0.98, 0.0, 1.02, 0.80);    // a gap of 0.45 m between y 0.80 and 1.25
  add_wall(m, 0.98, 1.25, 1.02, 2.0);
  ObstacleGrid g;
  g.set_map(m);
  g.update();
  AStarParams p;
  p.prefer_clearance = 0.28;
  const auto r = plan_astar(g, Pose2D{0.5, 1.0, 0.0}, Pose2D{1.5, 1.0, 0.0}, p);
  ASSERT_TRUE(r.found) << r.detail;
  for (size_t i = 1; i < r.poses.size(); ++i) {
    EXPECT_TRUE(g.drive_free(r.poses[i].x, r.poses[i].y));
  }
}

// Approach phase (user 2026-12-12): the straight approach to a goal right at a wall starts where the robot can turn.
TEST(AStar, ApproachLeadStartsWhereTheRobotCanTurn)
{
  auto m = box_map();
  add_wall(m, 0.0, 1.70, 2.0, 2.0);   // a bin / wall face at y 1.70
  ObstacleGrid g;
  g.set_map(m);
  g.update();
  const Pose2D goal{1.0, 1.55, M_PI / 2};   // 0.15 m from the face, facing it: 0.12 back is still inside 0.28
  EXPECT_DOUBLE_EQ(approach_lead_for(g, goal, 0.12, 0.0), 0.12);   // off: as before
  const double lead = approach_lead_for(g, goal, 0.12, 0.70);
  const double y = goal.y - lead;
  EXPECT_TRUE(g.rotate_free(1.0, y)) << lead;
  EXPECT_FALSE(g.rotate_free(1.0, y + 0.03)) << lead;   // the first such pose, not farther
  EXPECT_GT(lead, 0.12);
  EXPECT_LE(lead, 0.70);
  // no rotate-free pose within reach: the first drive-free one
  const double short_lead = approach_lead_for(g, goal, 0.12, 0.13);
  EXPECT_FALSE(g.rotate_free(1.0, goal.y - short_lead));
  EXPECT_TRUE(g.drive_free(1.0, goal.y - short_lead));
  EXPECT_DOUBLE_EQ(short_lead, 0.12);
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


// grid.carry_seen_only (user 2026-12-13): floor not seen yet (+ margin) is not drive-free, the path keeps to seen floor.
TEST(ObstacleGrid, UnseenFloorBlocksThePath)
{
  ObstacleGrid g;
  g.set_map(box_map());
  // seen: a corridor y 0.3..0.7 and a band x 1.3..1.7 up to y 1.7; the straight line y 1.0..1.5 is not seen
  g.set_unseen([](double x, double y) {
      return !((y >= 0.3 && y <= 0.7) || (x >= 1.3 && x <= 1.7 && y <= 1.7) || (x <= 0.7 && y <= 1.7));
    }, 0.05);
  g.update();
  EXPECT_FALSE(g.drive_free(1.0, 1.2));
  EXPECT_TRUE(g.drive_free(1.0, 0.5));
  const auto r = plan_astar(g, Pose2D{0.5, 1.2, 0.0}, Pose2D{1.5, 1.2, 0.0});
  ASSERT_TRUE(r.found);
  for (const auto & p : r.poses) {
    EXPECT_FALSE(p.x > 0.75 && p.x < 1.25 && p.y > 0.75) << p.x << ", " << p.y;
  }
  g.set_unseen({}, 0.0);   // off: straight across again
  g.update();
  EXPECT_TRUE(g.drive_free(1.0, 1.2));
}
