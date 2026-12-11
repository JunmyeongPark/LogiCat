// Floor sightings that are not floor objects: inside a bin's area, or on a LiDAR line (wall, wall box, bin side).
// The LiDAR rule is learning/smolvla/robot_run.py lidar_reject (used before a VLA pick), applied here before an
// object is recorded. Objects below the beam (cans, cartons, anything lying) give no points; a standing bottle gives
// a short blob (1-2 points, 0-1.3 cm at 0.66 m measured 2026-12-11); a wall or wall box a line longer than wall_len.
#ifndef LOGICAT_MISSION__PLANNING__SIGHTING_FILTER_HPP_
#define LOGICAT_MISSION__PLANNING__SIGHTING_FILTER_HPP_

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace logicat_mission
{

using ScanPoints = std::vector<std::pair<double, double>>;  // LiDAR returns in the map frame

// Length of the LiDAR cluster at (x, y): starts at the nearest point within `near`, grows through points closer than
// `gap` to one already in it. -1 = no point within `near` (the object is below the beam).
inline double lidar_cluster_length(const ScanPoints & pts, double x, double y, double near, double gap)
{
  size_t seed = pts.size();
  double best = near;
  for (size_t i = 0; i < pts.size(); ++i) {
    const double d = std::hypot(pts[i].first - x, pts[i].second - y);
    if (d <= best) {
      best = d;
      seed = i;
    }
  }
  if (seed == pts.size()) {
    return -1.0;
  }
  std::vector<bool> in(pts.size(), false);
  std::vector<size_t> cluster{seed}, frontier{seed};
  in[seed] = true;
  while (!frontier.empty()) {
    const auto i = frontier.back();
    frontier.pop_back();
    for (size_t j = 0; j < pts.size(); ++j) {
      if (!in[j] && std::hypot(pts[j].first - pts[i].first, pts[j].second - pts[i].second) < gap) {
        in[j] = true;
        cluster.push_back(j);
        frontier.push_back(j);
      }
    }
  }
  double len = 0.0;
  for (size_t a = 0; a < cluster.size(); ++a) {
    for (size_t b = a + 1; b < cluster.size(); ++b) {
      const auto & p = pts[cluster[a]];
      const auto & q = pts[cluster[b]];
      len = std::max(len, std::hypot(p.first - q.first, p.second - q.second));
    }
  }
  return len;
}

// (x, y) inside the bin's rectangle grown by `margin` on every side. The bin pose is its centre and the direction the
// robot faces when placing (target_planner.bin_poses): `along` runs that way, `across` beside it.
inline bool in_bin_area(double bx, double by, double byaw, double x, double y, double along, double across,
  double margin)
{
  const double dx = x - bx, dy = y - by;
  const double u = dx * std::cos(byaw) + dy * std::sin(byaw);
  const double v = -dx * std::sin(byaw) + dy * std::cos(byaw);
  return std::abs(u) <= along / 2.0 + margin && std::abs(v) <= across / 2.0 + margin;
}

}  // namespace logicat_mission

#endif  // LOGICAT_MISSION__PLANNING__SIGHTING_FILTER_HPP_
