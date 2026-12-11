// Sightings that are not floor objects (planning/sighting_filter.hpp).
#include <gtest/gtest.h>

#include <cmath>

#include "logicat_mission/planning/sighting_filter.hpp"

using logicat_mission::in_bin_area;
using logicat_mission::lidar_cluster_length;
using logicat_mission::ScanPoints;

namespace
{
// Beams 0.9 deg apart from the origin onto a wall x = wx, y in [y0, y1] (the real LiDAR's increment).
ScanPoints wall(double wx, double y0, double y1)
{
  ScanPoints p;
  const double step = 0.9 * M_PI / 180.0;
  for (double a = std::atan2(y0, wx); a <= std::atan2(y1, wx); a += step) {
    p.emplace_back(wx, wx * std::tan(a));
  }
  return p;
}
}  // namespace

TEST(SightingFilter, WallIsLong)
{
  const auto p = wall(0.6, -0.3, 0.3);
  EXPECT_GT(lidar_cluster_length(p, 0.58, 0.0, 0.10, 0.04), 0.5);
}

TEST(SightingFilter, StandingBottleIsShort)
{
  // As read on 2026-12-11: two points 1.1 cm apart at 0.69 m, background 1.78 m behind.
  ScanPoints p{{0.686, 0.076}, {0.689, 0.087}};
  auto bg = wall(1.78, -0.5, 0.5);
  p.insert(p.end(), bg.begin(), bg.end());
  const double len = lidar_cluster_length(p, 0.70, 0.08, 0.10, 0.04);
  EXPECT_GE(len, 0.0);
  EXPECT_LT(len, 0.12);
}

TEST(SightingFilter, BottleBesideWallStaysApart)
{
  // Bottle 10 cm in front of a wall: the gap between them is wider than lidar_gap.
  ScanPoints p{{0.48, -0.01}, {0.48, 0.0}, {0.48, 0.01}};
  auto w = wall(0.6, -0.4, 0.4);
  p.insert(p.end(), w.begin(), w.end());
  EXPECT_LT(lidar_cluster_length(p, 0.50, 0.0, 0.10, 0.04), 0.12);
}

TEST(SightingFilter, BelowTheBeam)
{
  EXPECT_LT(lidar_cluster_length(wall(1.0, -0.3, 0.3), 0.5, 0.0, 0.10, 0.04), 0.0);
  EXPECT_LT(lidar_cluster_length({}, 0.5, 0.0, 0.10, 0.04), 0.0);
}

TEST(SightingFilter, BinArea)
{
  // Bin at (2.217, 0.5), placed facing +x: 0.196 m along x, 0.246 across, 3 cm margin.
  const double bx = 2.217, by = 0.5;
  EXPECT_TRUE(in_bin_area(bx, by, 0.0, bx, by, 0.196, 0.246, 0.03));
  EXPECT_TRUE(in_bin_area(bx, by, 0.0, bx - 0.12, by + 0.14, 0.196, 0.246, 0.03));   // corner, inside the margin
  EXPECT_FALSE(in_bin_area(bx, by, 0.0, bx - 0.14, by, 0.196, 0.246, 0.03));         // 4.2 cm in front
  EXPECT_FALSE(in_bin_area(bx, by, 0.0, bx, by + 0.16, 0.196, 0.246, 0.03));
  // Turned 90 deg: the long side now runs along x.
  EXPECT_TRUE(in_bin_area(bx, by, M_PI / 2, bx + 0.14, by, 0.196, 0.246, 0.03));
  EXPECT_FALSE(in_bin_area(bx, by, M_PI / 2, bx, by + 0.14, 0.196, 0.246, 0.03));
}
