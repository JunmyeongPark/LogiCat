// Unit tests of the camera coverage grid and its frontier goals (docs/mission-flow.md).
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "logicat_mission/planning/coverage.hpp"
#include "logicat_mission/planning/lost_area.hpp"

using namespace logicat_mission;

namespace
{

// 2.0 x 1.0 m at 5 cm, walls on the border, optional wall across x = wall_x.
nav_msgs::msg::OccupancyGrid make_map(double wall_x = -1.0, int width = 40, double origin_x = 0.0)
{
  nav_msgs::msg::OccupancyGrid m;
  m.info.resolution = 0.05;
  m.info.width = width;
  m.info.height = 20;
  m.info.origin.position.x = origin_x;
  m.data.assign(m.info.width * m.info.height, 0);
  for (int y = 0; y < 20; ++y) {
    for (int x = 0; x < width; ++x) {
      const double wx = origin_x + (x + 0.5) * 0.05;
      const bool border = x == 0 || y == 0 || x == width - 1 || y == 19;
      const bool wall = wall_x > 0.0 && std::abs(wx - wall_x) < 0.03;
      if (border || wall) {
        m.data[y * width + x] = 100;
      }
    }
  }
  return m;
}

int8_t coverage_at(const CoverageGrid & g, double x, double y)
{
  const auto m = g.to_msg();
  const int cx = static_cast<int>(std::floor((x - m.info.origin.position.x) / m.info.resolution));
  const int cy = static_cast<int>(std::floor((y - m.info.origin.position.y) / m.info.resolution));
  return m.data[cy * m.info.width + cx];
}

}  // namespace

TEST(Coverage, nothing_seen_no_frontier)
{
  CoverageGrid g;
  EXPECT_FALSE(g.next_frontier(Pose2D{0.2, 0.5, 0.0}).has_value());
  g.set_map(make_map());
  EXPECT_FALSE(g.next_frontier(Pose2D{0.2, 0.5, 0.0}).has_value());
}

TEST(Coverage, view_marks_floor_in_range_and_gives_a_frontier_ahead)
{
  CoverageGrid g;
  g.set_map(make_map());
  g.mark_view(0.2, 0.5, 0.0);
  g.mark_footprint(Pose2D{0.1, 0.5, 0.0});
  EXPECT_GT(g.seen_cells(), 0u);
  EXPECT_EQ(coverage_at(g, 0.6, 0.5), 0);    // 0.4 m ahead: seen
  EXPECT_EQ(coverage_at(g, 0.25, 0.5), -1);  // nearer than the view (0.091 m)
  EXPECT_EQ(coverage_at(g, 0.36, 0.3), -1);  // hidden by the jaw (near right)
  EXPECT_EQ(coverage_at(g, 0.36, 0.7), 0);   // near left is seen
  g.mark_footprint(Pose2D{0.1, 0.5, 0.0});
  EXPECT_EQ(coverage_at(g, 0.1, 0.5), 0);    // the robot stood there
  EXPECT_EQ(coverage_at(g, 1.6, 0.5), -1);   // beyond the view (0.61 m)
  EXPECT_EQ(coverage_at(g, 0.025, 0.5), 100);
  const auto f = g.next_frontier(Pose2D{0.2, 0.5, 0.0});
  ASSERT_TRUE(f.has_value());
  EXPECT_GT(f->x, 0.2);
  EXPECT_LT(std::abs(f->yaw), 1.2);  // facing forward, not back
}

TEST(Coverage, walls_stop_the_view)
{
  CoverageParams p;
  p.view = {{0.1, 0.5}, {0.1, -0.5}, {1.8, -0.9}, {1.8, 0.9}};
  CoverageGrid g(p);
  g.set_map(make_map(1.0));
  g.mark_view(0.2, 0.5, 0.0);
  EXPECT_EQ(coverage_at(g, 0.8, 0.5), 0);
  EXPECT_EQ(coverage_at(g, 1.4, 0.5), -1);  // behind the wall
}

TEST(Coverage, skipped_goal_is_not_offered_again)
{
  CoverageGrid g;
  g.set_map(make_map());
  g.mark_view(0.2, 0.5, 0.0);
  const Pose2D robot{0.2, 0.5, 0.0};
  const auto f1 = g.next_frontier(robot);
  ASSERT_TRUE(f1.has_value());
  g.skip(*f1);
  const auto f2 = g.next_frontier(robot);
  if (f2) {
    EXPECT_GT(std::hypot(f2->x - f1->x, f2->y - f1->y), 0.1);
  }
}

TEST(Coverage, all_seen_no_frontier)
{
  CoverageParams p;
  p.view = {{-2.5, -2.5}, {2.5, -2.5}, {2.5, 2.5}, {-2.5, 2.5}};  // look all around
  p.view_margin = 0.0;
  CoverageGrid g(p);
  g.set_map(make_map());
  g.mark_view(0.5, 0.5, 0.0);
  g.mark_view(1.5, 0.5, 0.0);
  EXPECT_FALSE(g.next_frontier(Pose2D{1.0, 0.5, 0.0}).has_value());
}

TEST(Coverage, seen_cells_survive_a_growing_map)
{
  CoverageGrid g;
  g.set_map(make_map());
  g.mark_view(0.2, 0.5, 0.0);
  const auto before = g.seen_cells();
  g.set_map(make_map(-1.0, 60, -0.5));  // map grew by 0.5 m on each side in x
  EXPECT_EQ(g.seen_cells(), before);
  EXPECT_EQ(coverage_at(g, 0.6, 0.5), 0);
}

TEST(Coverage, goals_keep_clear_of_walls_and_skips_hold)
{
  CoverageGrid g;
  g.set_map(make_map(1.0));
  g.mark_view(0.5, 0.5, M_PI / 2);  // looking at the side wall: frontiers run close to walls
  const Pose2D robot{0.5, 0.5, 0.0};
  const auto m = g.to_msg();
  for (int i = 0; i < 20; ++i) {
    const auto f = g.next_frontier(robot);
    if (!f) {
      break;
    }
    // the footprint (x -0.21..0.10, y +-0.158) at the goal yaw lies on free cells
    for (double fx = -0.21; fx <= 0.10; fx += 0.02) {
      for (double fy = -0.158; fy <= 0.158; fy += 0.02) {
        const double x = f->x + std::cos(f->yaw) * fx - std::sin(f->yaw) * fy;
        const double y = f->y + std::sin(f->yaw) * fx + std::cos(f->yaw) * fy;
        EXPECT_NE(coverage_at(g, x, y), 100) << "goal footprint in a wall at (" << f->x << ", " << f->y << ")";
      }
    }
    g.skip(*f);
    const auto again = g.next_frontier(robot);
    if (again) {
      EXPECT_GT(std::hypot(again->x - f->x, again->y - f->y), 0.25) << "skipped goal offered again";
    }
  }
}

TEST(Coverage, static_path_ignores_floor_objects_and_respects_walls)
{
  CoverageGrid g;
  g.set_map(make_map(1.0));  // wall across x = 1.0: no way from left to right
  EXPECT_TRUE(g.static_path(Pose2D{0.3, 0.5, 0.0}, Pose2D{1.7, 0.5, 0.0}).empty());
  g.set_map(make_map());
  const auto p = g.static_path(Pose2D{0.3, 0.5, 0.0}, Pose2D{1.7, 0.5, 0.0});
  ASSERT_FALSE(p.empty());
  EXPECT_NEAR(p.front().first, 0.3, 0.05);
  EXPECT_NEAR(p.back().first, 1.7, 0.05);
}

// Straight moves before a turn (turn_clearance.hpp): walls and boxes block, unknown cells and the map border too
// only when the footprint leaves the map.
TEST(Coverage, footprint_clear_on_walls_not_on_unknown)
{
  CoverageGrid g;
  EXPECT_TRUE(g.footprint_clear(Pose2D{0.5, 0.5, 0.0}));  // no map: Nav2 checks alone
  auto m = make_map(1.2);
  // unknown patch around (0.5, 0.5): cells under the robot often are
  for (int y = 8; y < 12; ++y) {
    for (int x = 8; x < 12; ++x) {
      m.data[y * 40 + x] = -1;
    }
  }
  g.set_map(m);
  EXPECT_TRUE(g.footprint_clear(Pose2D{0.5, 0.5, 0.0}));
  EXPECT_TRUE(g.footprint_clear(Pose2D{1.0, 0.5, 0.0}));          // front 1.10 m, wall at 1.2
  EXPECT_FALSE(g.footprint_clear(Pose2D{1.1, 0.5, 0.0}));         // front 1.20 m: on the wall
  EXPECT_FALSE(g.footprint_clear(Pose2D{1.0, 0.5, 0.0}, 0.06));   // with a margin
  EXPECT_FALSE(g.footprint_clear(Pose2D{0.5, 0.2, 0.0}));         // side on the border wall
  EXPECT_FALSE(g.footprint_clear(Pose2D{0.1, 0.5, 0.0}));         // back out of the map / on the border
}

// ---- floor forgotten when an object may have moved (docs/coverage-invalidation-design.md) ----

namespace
{

// Sees the whole 2.0 x 1.0 m map (a view polygon all around the camera).
CoverageGrid all_seen(const nav_msgs::msg::OccupancyGrid & m, CoverageParams p = CoverageParams())
{
  p.view = {{-2.5, -2.5}, {2.5, -2.5}, {2.5, 2.5}, {-2.5, 2.5}};
  p.view_margin = 0.0;
  CoverageGrid g(p);
  g.set_map(m);
  g.mark_view(0.5, 0.5, 0.0);
  g.mark_view(1.5, 0.5, 0.0);
  return g;
}

size_t count_value(const nav_msgs::msg::OccupancyGrid & m, int8_t v)
{
  return static_cast<size_t>(std::count(m.data.begin(), m.data.end(), v));
}

}  // namespace

TEST(Coverage, floor_outside_the_view_and_behind_a_box_stays_unseen)
{
  CoverageParams p;
  p.view = {{0.1, 0.5}, {0.1, -0.5}, {1.8, -0.9}, {1.8, 0.9}};
  CoverageGrid g(p);
  auto m = make_map();
  for (int y = 9; y <= 10; ++y) {   // box x 0.75-0.85, y 0.45-0.55 (below the camera, but it hides the floor behind)
    for (int x = 15; x <= 16; ++x) {
      m.data[y * 40 + x] = 100;
    }
  }
  g.set_map(m);
  g.mark_view(0.2, 0.5, 0.0);
  EXPECT_EQ(coverage_at(g, 0.6, 0.5), 0);     // in view, in line of sight
  EXPECT_EQ(coverage_at(g, 0.8, 0.5), 100);   // the box
  EXPECT_EQ(coverage_at(g, 1.2, 0.5), -1);    // behind the box
  EXPECT_EQ(coverage_at(g, 1.2, 0.85), 0);    // beside it, seen past it
  EXPECT_EQ(coverage_at(g, 0.2, 0.85), -1);   // beside the camera, outside the view
}

TEST(Coverage, forget_seen_clears_only_the_camera_coverage)
{
  auto m = make_map();
  for (int y = 9; y <= 10; ++y) {   // a box inside the circle
    for (int x = 19; x <= 20; ++x) {
      m.data[y * 40 + x] = 100;
    }
  }
  m.data[10 * 40 + 23] = -1;        // an unknown cell inside the circle
  auto g = all_seen(m);
  const auto before = g.to_msg();
  g.forget_seen(1.0, 0.5, 0.2, 7);
  const auto after = g.to_msg();
  EXPECT_EQ(coverage_at(g, 1.0, 0.65), -1);   // free floor in the circle: not seen again
  EXPECT_EQ(coverage_at(g, 0.85, 0.5), -1);
  EXPECT_EQ(coverage_at(g, 1.0, 0.5), 100);   // the box stays a box
  EXPECT_EQ(coverage_at(g, 1.17, 0.52), -1);  // the unknown cell stays unknown
  EXPECT_EQ(coverage_at(g, 0.7, 0.5), 0);     // outside the circle: still seen
  EXPECT_EQ(coverage_at(g, 1.3, 0.5), 0);
  // Walls and boxes are exactly the map's: the SLAM map itself is not changed.
  EXPECT_EQ(count_value(after, 100), count_value(before, 100));
  for (size_t i = 0; i < m.data.size(); ++i) {
    EXPECT_EQ(after.data[i] == 100, m.data[i] >= 65) << "cell " << i;
  }
  ASSERT_EQ(g.forgotten().size(), 1u);
  EXPECT_EQ(g.forgotten()[0].object_id, 7);
}

TEST(Coverage, forgotten_floor_survives_a_growing_map)
{
  auto g = all_seen(make_map());
  g.forget_seen(1.0, 0.5, 0.2, 7);
  g.set_map(make_map(-1.0, 60, -0.5));   // map grew by 0.5 m on each side in x
  EXPECT_EQ(coverage_at(g, 1.0, 0.6), -1);
  EXPECT_EQ(coverage_at(g, 0.6, 0.5), 0);
  ASSERT_EQ(g.forgotten().size(), 1u);
  EXPECT_NEAR(g.forgotten()[0].x, 1.0, 1e-9);   // map coordinates, not cells
  g.object_found(7);
  EXPECT_TRUE(g.forgotten().empty());
  EXPECT_EQ(coverage_at(g, 1.0, 0.6), -1);      // found again: the floor is still not seen
}

TEST(Coverage, a_new_view_marks_only_what_the_camera_sees_of_the_forgotten_floor)
{
  CoverageParams p;
  p.view = {{-2.5, -2.5}, {2.5, -2.5}, {2.5, 2.5}, {-2.5, 2.5}};   // to see the whole map first
  p.view_margin = 0.0;
  p.drive_view = CoverageParams().view;   // the measured observation polygon, used here through drive = true
  CoverageGrid g(p);
  g.set_map(make_map());
  g.mark_view(0.5, 0.5, 0.0);
  g.mark_view(1.5, 0.5, 0.0);
  g.forget_seen(1.0, 0.5, 0.2, 7);
  g.mark_view(0.75, 0.5, 0.0, true);            // camera 0.25 m before the circle, facing it
  EXPECT_EQ(coverage_at(g, 0.925, 0.625), 0);   // in the view again
  EXPECT_EQ(coverage_at(g, 0.925, 0.375), -1);  // near right: hidden by the jaw
  EXPECT_EQ(coverage_at(g, 0.81, 0.51), -1);    // nearer than the view
  EXPECT_EQ(coverage_at(g, 1.5, 0.5), 0);       // outside the circle: seen all along
}

TEST(Coverage, forgotten_floor_gives_a_frontier_goal_facing_it)
{
  auto g = all_seen(make_map());
  EXPECT_FALSE(g.next_frontier(Pose2D{0.3, 0.5, 0.0}).has_value());
  g.forget_seen(1.0, 0.5, 0.2, 7);
  const auto f = g.next_frontier(Pose2D{0.3, 0.5, 0.0});
  ASSERT_TRUE(f.has_value());
  const double d = std::hypot(1.0 - f->x, 0.5 - f->y);
  EXPECT_GT(d, 0.2);                               // stands outside the forgotten floor
  EXPECT_LT(d, 0.2 + 0.40 + 0.1);                  // within standoff of its edge
  const double to_centre = std::atan2(0.5 - f->y, 1.0 - f->x);
  EXPECT_LT(std::abs(std::remainder(f->yaw - to_centre, 2.0 * M_PI)), 1.0);   // looking at it
}

// Design 7.4: a pocket of 2 x 2 cells (an object pushed against a wall) is shorter than min_frontier (0.20 < 0.35 m):
// dropped as an ordinary frontier, kept when it is forgotten floor.
TEST(Coverage, small_forgotten_pocket_by_a_wall_still_gives_a_goal)
{
  const Pose2D robot{0.3, 0.5, 0.0};
  auto plain = all_seen(make_map());
  plain.forget_seen(1.0, 0.1, 0.06, 7);
  plain.object_found(7);                       // same unseen cells, no record: an ordinary small frontier
  EXPECT_EQ(coverage_at(plain, 0.975, 0.075), -1);
  EXPECT_EQ(coverage_at(plain, 1.025, 0.125), -1);
  EXPECT_EQ(coverage_at(plain, 0.925, 0.075), 0);   // only 2 x 2 cells
  EXPECT_FALSE(plain.next_frontier(robot).has_value());

  auto g = all_seen(make_map());
  g.forget_seen(1.0, 0.1, 0.06, 7);
  const auto f = g.next_frontier(robot);
  ASSERT_TRUE(f.has_value());
  EXPECT_LT(std::hypot(1.0 - f->x, 0.1 - f->y), 0.06 + 0.40 + 0.1);   // stands at the pocket
}

// Design 5 (cost): forgotten floor is looked at before any other frontier, even a nearer and larger one.
TEST(Coverage, forgotten_floor_is_chosen_before_nearer_frontiers)
{
  const Pose2D robot{0.3, 0.5, 0.0};
  auto g = all_seen(make_map());
  g.forget_seen(0.75, 0.5, 0.25, 1);
  g.object_found(1);                           // an ordinary unseen patch right ahead
  const auto plain = g.next_frontier(robot);
  ASSERT_TRUE(plain.has_value());
  EXPECT_LT(std::hypot(0.75 - plain->x, 0.5 - plain->y), 0.25 + 0.40 + 0.1);
  g.forget_seen(1.6, 0.5, 0.15, 2);            // a lost object, farther away
  const auto f = g.next_frontier(robot);
  ASSERT_TRUE(f.has_value());
  EXPECT_LT(std::hypot(1.6 - f->x, 0.5 - f->y), 0.15 + 0.40 + 0.1);
}

// Design 7.5: visited goals (K4) near forgotten floor are offered again, unreachable ones (P4) are not; visited
// goals far from it stay out.
TEST(Coverage, forgetting_floor_clears_visited_goals_near_it_only)
{
  const Pose2D robot{0.3, 0.5, 0.0};
  auto g = all_seen(make_map());
  g.forget_seen(1.0, 0.5, 0.2, 7);
  const auto first = g.next_frontier(robot);
  ASSERT_TRUE(first.has_value());
  g.object_found(7);
  g.mark_view(1.0, 0.5, 0.0);                  // looked at it again from there: all seen
  EXPECT_FALSE(g.next_frontier(robot).has_value());

  g.skip(*first, FrontierSkip::Visited);       // K4 at that goal
  g.skip(Pose2D{0.1, 0.1, 0.0}, FrontierSkip::Visited);   // a visit farther than 0.2 + standoff + skip_radius
  ASSERT_EQ(g.skipped(FrontierSkip::Visited), 2u);
  g.forget_seen(1.0, 0.5, 0.2, 8);             // another object lost at the same place
  EXPECT_EQ(g.skipped(FrontierSkip::Visited), 1u);   // the near visit is cleared, the far one kept
  const auto again = g.next_frontier(robot);
  ASSERT_TRUE(again.has_value());              // offered again although it was visited
  EXPECT_LT(std::hypot(1.0 - again->x, 0.5 - again->y), 0.2 + 0.40 + 0.1);

  g.skip(*again, FrontierSkip::Unreachable);   // P4: no path to that goal
  g.forget_seen(1.0, 0.5, 0.2, 9);
  EXPECT_EQ(g.skipped(FrontierSkip::Unreachable), 1u);   // unreachable goals are not forgiven
  if (const auto other = g.next_frontier(robot)) {
    EXPECT_GE(std::hypot(other->x - again->x, other->y - again->y), 0.3);   // skip_radius
  }
}

// p3_hidden 12-07: the planner refuses a goal whose centre lies within the inscribed radius of a wall even when
// the footprint fits (the box corner 0.126 m ahead, just past the front edge 0.10 + margin 0.02); such a goal was
// the only one at the corner and got skipped as unreachable.
TEST(Coverage, goal_centre_keeps_clear_of_a_wall_just_ahead)
{
  auto m = make_map();
  m.data[10 * 40 + 23] = 100;   // cell x 1.15..1.20, y 0.50..0.55: 0.15 m ahead of the goal below
  const Pose2D goal{1.0, 0.5, 0.0};
  CoverageParams loose;
  loose.goal_clearance = 0.0;
  auto g0 = all_seen(m, loose);
  EXPECT_TRUE(g0.goal_fits(goal));    // the footprint (+ margin) alone fits: front edge at 1.12
  auto g = all_seen(m);
  EXPECT_FALSE(g.goal_fits(goal));    // the centre is 0.15 m from the wall (< 0.178)
  EXPECT_TRUE(g.goal_fits(Pose2D{0.95, 0.5, 0.0}));   // 0.20 m back it is fine
}

// p3_hidden 12-07: one visit facing west blocked the goal facing the corner to the north from the same spot.
TEST(Coverage, visited_goal_blocks_only_goals_facing_the_same_way_from_no_deeper)
{
  CoverageGrid g;
  g.set_map(make_map());
  g.mark_view(0.2, 0.5, 0.0);
  const Pose2D robot{0.2, 0.5, 0.0};
  const auto f1 = g.next_frontier(robot);
  ASSERT_TRUE(f1.has_value());

  auto turned = g;   // visited at the same spot, looking 90 deg away: the goal is still offered
  turned.skip(Pose2D{f1->x, f1->y, f1->yaw + M_PI / 2.0}, FrontierSkip::Visited);
  const auto f2 = turned.next_frontier(robot);
  ASSERT_TRUE(f2.has_value());
  EXPECT_NEAR(f2->x, f1->x, 1e-9);
  EXPECT_NEAR(f2->y, f1->y, 1e-9);

  g.skip(*f1, FrontierSkip::Visited);   // visited facing that way: nothing near it facing the same way, from no deeper
  if (const auto f3 = g.next_frontier(robot)) {
    const bool far = std::hypot(f3->x - f1->x, f3->y - f1->y) >= 0.3;
    const bool other_way = std::abs(std::remainder(f3->yaw - f1->yaw, 2.0 * M_PI)) >= M_PI / 4.0;
    const bool deeper = (f3->x - f1->x) * std::cos(f1->yaw) + (f3->y - f1->y) * std::sin(f1->yaw) >= 0.10;
    EXPECT_TRUE(far || other_way || deeper);
  }

  // p3_hidden 12-07: visited 0.15 m behind it, looking the same way: a look from deeper in is offered; visited
  // 0.15 m ahead of it: not (it would look from farther back at what was seen).
  auto behind = turned;
  behind.skip(Pose2D{f1->x - 0.15 * std::cos(f1->yaw), f1->y - 0.15 * std::sin(f1->yaw), f1->yaw},
    FrontierSkip::Visited);
  const auto f5 = behind.next_frontier(robot);
  ASSERT_TRUE(f5.has_value());
  EXPECT_NEAR(f5->x, f1->x, 1e-9);
  EXPECT_NEAR(f5->y, f1->y, 1e-9);
  auto ahead = turned;
  ahead.skip(Pose2D{f1->x + 0.15 * std::cos(f1->yaw), f1->y + 0.15 * std::sin(f1->yaw), f1->yaw},
    FrontierSkip::Visited);
  if (const auto f6 = ahead.next_frontier(robot)) {
    EXPECT_GT(std::hypot(f6->x - f1->x, f6->y - f1->y), 1e-6);
  }

  auto blocked = turned;   // unreachable blocks every heading
  blocked.skip(Pose2D{f1->x, f1->y, f1->yaw + M_PI / 2.0}, FrontierSkip::Unreachable);
  if (const auto f4 = blocked.next_frontier(robot)) {
    EXPECT_GE(std::hypot(f4->x - f1->x, f4->y - f1->y), 0.3);
  }
}

TEST(Coverage, view_polygon_follows_the_arm_pose)
{
  const std::vector<double> observe{0.0, -0.446, -1.072, 1.985};
  const std::vector<double> carry{0.0, -1.0, 0.7, 0.3};
  EXPECT_EQ(view_polygon_for(observe, observe, carry, 0.05), ViewPolygon::Observe);
  EXPECT_EQ(view_polygon_for({0.5, -0.45, -1.06, 1.99}, observe, carry, 0.05), ViewPolygon::Observe);  // joint1 free
  EXPECT_EQ(view_polygon_for({0.0, -0.98, 0.71, 0.3}, observe, carry, 0.05), ViewPolygon::Drive);
  EXPECT_EQ(view_polygon_for({0.0, -0.7, -0.2, 1.1}, observe, carry, 0.05), ViewPolygon::None);   // moving
  EXPECT_EQ(view_polygon_for({0.0, -0.446}, observe, carry, 0.05), ViewPolygon::None);           // no joints
}

TEST(Coverage, lost_area_by_cause)
{
  LostAreaParams p;
  const Pose2D robot{1.0, 2.0, M_PI / 2};   // facing +y
  const std::pair<double, double> record{3.0, 4.0};
  auto a = lost_area(LostCause::PickNotFound, robot, record, p);
  ASSERT_TRUE(a);
  EXPECT_NEAR(a->x, 3.0, 1e-9);   // around its record, not the robot
  EXPECT_NEAR(a->y, 4.0, 1e-9);
  EXPECT_NEAR(a->radius, p.pick_radius, 1e-9);
  a = lost_area(LostCause::DroppedCarrying, robot, record, p);   // record = where it was picked: not used
  ASSERT_TRUE(a);
  EXPECT_NEAR(a->x, 1.0, 1e-9);
  EXPECT_NEAR(a->y, 2.0 + p.carry_drop_x, 1e-9);
  EXPECT_NEAR(a->radius, p.carry_radius, 1e-9);
  for (auto c : {LostCause::PlaceMissed, LostCause::DroppedAtPlace}) {
    a = lost_area(c, robot, record, p);
    ASSERT_TRUE(a);
    EXPECT_NEAR(a->y, 2.0 + p.bin_distance, 1e-9);   // the bin centre ahead
    EXPECT_NEAR(a->radius, p.place_radius, 1e-9);
  }
  a = lost_area(LostCause::PutDownFailed, robot, record, p);
  ASSERT_TRUE(a);
  EXPECT_NEAR(a->y, 2.0 + p.floor_x, 1e-9);
  EXPECT_NEAR(a->radius, p.put_down_radius, 1e-9);
  EXPECT_FALSE(lost_area(LostCause::DroppedCarrying, std::nullopt, record, p));   // no robot pose
  EXPECT_FALSE(lost_area(LostCause::PickNotFound, robot, std::nullopt, p));       // no record
}

// Boxes move (2026-12-11): the LiDAR's view on top of the map. A box seen now hides the floor behind it and is no
// floor; a box of the map that is gone hides nothing and its floor is floor to look at.
TEST(Coverage, live_box_hides_the_floor_and_a_gone_map_box_does_not)
{
  CoverageParams p;
  p.view = {{0.1, 0.5}, {0.1, -0.5}, {1.8, -0.9}, {1.8, 0.9}};
  auto m = make_map();
  for (int y = 9; y <= 10; ++y) {   // map box x 0.75-0.85, y 0.45-0.55
    for (int x = 15; x <= 16; ++x) {
      m.data[y * 40 + x] = 100;
    }
  }
  CoverageGrid g(p);
  g.set_map(m);
  // live: the map box is gone, a new box at x 0.75-0.85, y 0.75-0.85
  g.set_live([](double x, double y, double) {
      if (x > 0.74 && x < 0.86 && y > 0.74 && y < 0.86) {return 100;}
      if (x > 0.74 && x < 0.86 && y > 0.44 && y < 0.56) {return 0;}
      return -128;
    });
  g.mark_view(0.2, 0.5, 0.0);
  EXPECT_EQ(coverage_at(g, 0.8, 0.5), 0);     // the gone box's floor: seen
  EXPECT_EQ(coverage_at(g, 1.2, 0.5), 0);     // and the floor behind it
  EXPECT_EQ(coverage_at(g, 0.8, 0.8), 100);   // the new box
  EXPECT_EQ(coverage_at(g, 1.0, 0.9), -1);    // behind the new box
  EXPECT_FALSE(g.footprint_clear(Pose2D{0.8, 0.8, 0.0}));   // the robot cannot stand on the new box
  EXPECT_TRUE(g.footprint_clear(Pose2D{0.8, 0.5, 0.0}));    // nor is it kept off the gone one
  g.set_live({});                             // layer off: the map again
  EXPECT_EQ(coverage_at(g, 0.8, 0.5), 100);
  EXPECT_FALSE(g.footprint_clear(Pose2D{0.8, 0.5, 0.0}));
  EXPECT_EQ(coverage_at(g, 0.8, 0.8), -1);    // it was a box while the camera looked: not seen
}

TEST(Coverage, live_layer_does_not_free_unknown_cells)
{
  auto m = make_map();
  m.data[10 * 40 + 20] = -1;
  CoverageGrid g;
  g.set_map(m);
  g.set_live([](double, double, double) {return 0;});
  g.mark_view(0.2, 0.5, 0.0);
  EXPECT_EQ(coverage_at(g, 1.025, 0.525), -1);   // still unknown, not floor
}
