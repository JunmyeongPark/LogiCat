// Unit tests of the camera coverage grid and its frontier goals (docs/mission-flow.md).
#include <gtest/gtest.h>

#include <cmath>

#include "logicat_mission/planning/coverage.hpp"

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
  EXPECT_GT(g.seen_cells(), 0u);
  EXPECT_EQ(coverage_at(g, 0.6, 0.5), 0);    // 0.4 m ahead: seen
  EXPECT_EQ(coverage_at(g, 0.25, 0.5), 0);   // closer than range_min, but the robot stands there
  EXPECT_EQ(coverage_at(g, 1.6, 0.5), -1);   // beyond range_max
  EXPECT_EQ(coverage_at(g, 0.025, 0.5), 100);
  const auto f = g.next_frontier(Pose2D{0.2, 0.5, 0.0});
  ASSERT_TRUE(f.has_value());
  EXPECT_GT(f->x, 0.2);
  EXPECT_LT(std::abs(f->yaw), 1.2);  // facing forward, not back
}

TEST(Coverage, walls_stop_the_view)
{
  CoverageParams p;
  p.range_max = 1.8;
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
  p.range_max = 2.5;
  p.half_fov = M_PI;  // look all around
  p.range_min = 0.0;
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
