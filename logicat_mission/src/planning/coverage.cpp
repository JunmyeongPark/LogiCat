#include "logicat_mission/planning/coverage.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>

#include "logicat_mission/tasks/floor_geometry.hpp"

namespace logicat_mission
{

// ---- CoverageGrid --------------------------------------------------------------------------------------------

void CoverageGrid::set_map(const nav_msgs::msg::OccupancyGrid & map)
{
  const bool same = has_map() && map.info.width == map_.info.width && map.info.height == map_.info.height &&
    map.info.resolution == map_.info.resolution &&
    map.info.origin.position.x == map_.info.origin.position.x &&
    map.info.origin.position.y == map_.info.origin.position.y;
  if (same) {
    map_ = map;
    return;
  }
  // Map grew or moved (Cartographer): carry the seen cells over by world position.
  std::vector<std::pair<double, double>> old_seen;
  if (has_map()) {
    for (int cy = 0; cy < height(); ++cy) {
      for (int cx = 0; cx < width(); ++cx) {
        if (seen(cx, cy)) {
          old_seen.emplace_back(wx(cx), wy(cy));
        }
      }
    }
  }
  map_ = map;
  seen_.assign(map_.data.size(), 0);
  for (const auto & [x, y] : old_seen) {
    int cx, cy;
    if (cell(x, y, cx, cy)) {
      seen_[cy * width() + cx] = 1;
    }
  }
}

bool CoverageGrid::cell(double x, double y, int & cx, int & cy) const
{
  if (!has_map()) {
    return false;
  }
  cx = static_cast<int>(std::floor((x - map_.info.origin.position.x) / map_.info.resolution));
  cy = static_cast<int>(std::floor((y - map_.info.origin.position.y) / map_.info.resolution));
  return cx >= 0 && cy >= 0 && cx < width() && cy < height();
}

bool CoverageGrid::free(int cx, int cy) const
{
  const int v = value(cx, cy);
  return v >= 0 && v < p_.free_below;
}

void CoverageGrid::mark_view(double x, double y, double heading)
{
  if (!has_map()) {
    return;
  }
  const double res = map_.info.resolution;
  // The floor under and next to the robot is below the camera's view but the robot stands there.
  const int n = static_cast<int>(std::ceil(p_.self_radius / res));
  int ox, oy;
  if (cell(x, y, ox, oy)) {
    for (int dy = -n; dy <= n; ++dy) {
      for (int dx = -n; dx <= n; ++dx) {
        const int cx = ox + dx;
        const int cy = oy + dy;
        if (cx >= 0 && cy >= 0 && cx < width() && cy < height() && free(cx, cy) &&
          std::hypot(dx * res, dy * res) <= p_.self_radius)
        {
          seen_[cy * width() + cx] = 1;
        }
      }
    }
  }
  // Rays close enough that neighbouring rays at range_max are less than a cell apart.
  const int rays = std::max(3, static_cast<int>(std::ceil(2.0 * p_.half_fov * p_.range_max / res)) + 1);
  const double step = res * 0.5;
  for (int i = 0; i < rays; ++i) {
    const double a = heading - p_.half_fov + 2.0 * p_.half_fov * i / (rays - 1);
    const double c = std::cos(a);
    const double s = std::sin(a);
    for (double r = 0.0; r <= p_.range_max; r += step) {
      int cx, cy;
      if (!cell(x + r * c, y + r * s, cx, cy)) {
        break;
      }
      const int v = value(cx, cy);
      if (v < 0 || v >= p_.free_below) {  // wall, box or unknown: the view stops here
        if (v >= p_.occupied_from || v < 0) {
          break;
        }
        continue;  // uncertain cell between free and occupied: see past it, do not mark it
      }
      if (r >= p_.range_min) {
        seen_[cy * width() + cx] = 1;
      }
    }
  }
}

std::optional<Pose2D> CoverageGrid::next_frontier(const Pose2D & robot) const
{
  if (!has_map()) {
    return std::nullopt;
  }
  const int w = width();
  const int h = height();
  const double res = map_.info.resolution;
  // Frontier cell: free, not seen, with a seen free 4-neighbour.
  std::vector<uint8_t> frontier(map_.data.size(), 0);
  const int d4[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
  for (int cy = 1; cy + 1 < h; ++cy) {
    for (int cx = 1; cx + 1 < w; ++cx) {
      if (!free(cx, cy) || seen(cx, cy)) {
        continue;
      }
      for (const auto & d : d4) {
        if (free(cx + d[0], cy + d[1]) && seen(cx + d[0], cy + d[1])) {
          frontier[cy * w + cx] = 1;
          break;
        }
      }
    }
  }
  // Clusters (8-connected), ranked by cost.
  std::vector<uint8_t> visited(map_.data.size(), 0);
  std::optional<Pose2D> best;
  double best_cost = std::numeric_limits<double>::max();
  for (int start = 0; start < w * h; ++start) {
    if (!frontier[start] || visited[start]) {
      continue;
    }
    std::vector<int> cluster;
    std::deque<int> open{start};
    visited[start] = 1;
    while (!open.empty()) {
      const int i = open.front();
      open.pop_front();
      cluster.push_back(i);
      const int cx = i % w;
      const int cy = i / w;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          const int nx = cx + dx;
          const int ny = cy + dy;
          if (nx < 0 || ny < 0 || nx >= w || ny >= h) {
            continue;
          }
          const int j = ny * w + nx;
          if (frontier[j] && !visited[j]) {
            visited[j] = 1;
            open.push_back(j);
          }
        }
      }
    }
    if (cluster.size() * res < p_.min_frontier) {
      continue;
    }
    // A frontier often wraps around the seen area, so its centroid can lie inside it. Score frontier cells
    // instead: unseen floor within range_max in front of them (what a scan from there would add).
    const size_t stride = std::max<size_t>(1, static_cast<size_t>(std::round(0.1 / res)));
    for (size_t k = 0; k < cluster.size(); k += stride) {
      const int fi = cluster[k];
      const double fx = wx(fi % w);
      const double fy = wy(fi / w);
      bool skipped = false;
      for (const auto & s : skipped_) {
        // Compare with the frontier point the skipped goal faced.
        const double sx = s.x + p_.standoff * std::cos(s.yaw);
        const double sy = s.y + p_.standoff * std::sin(s.yaw);
        skipped = skipped || std::hypot(sx - fx, sy - fy) < p_.skip_radius;
      }
      if (skipped) {
        continue;
      }
      const auto [area, yaw] = unseen_around(fi % w, fi / w);
      if (area <= 0.0) {
        continue;
      }
      // Stand back from the frontier into the seen area, facing the unseen floor.
      Pose2D goal{fx, fy, yaw};
      for (double back = p_.standoff; back >= 0.0; back -= res) {
        int gx, gy;
        if (cell(fx - back * std::cos(yaw), fy - back * std::sin(yaw), gx, gy) && free(gx, gy)) {
          goal = Pose2D{wx(gx), wy(gy), yaw};
          break;
        }
      }
      const double cost = std::hypot(goal.x - robot.x, goal.y - robot.y) - p_.gain * area / p_.range_max;
      if (cost < best_cost) {
        best_cost = cost;
        best = goal;
      }
    }
  }
  return best;
}

// Unseen free floor within range_max of a cell: area [m^2] and the direction of its centre.
std::pair<double, double> CoverageGrid::unseen_around(int cx, int cy) const
{
  const double res = map_.info.resolution;
  const int n = static_cast<int>(std::ceil(p_.range_max / res));
  double sx = 0.0, sy = 0.0;
  size_t count = 0;
  for (int dy = -n; dy <= n; ++dy) {
    for (int dx = -n; dx <= n; ++dx) {
      const int x = cx + dx;
      const int y = cy + dy;
      if (x < 0 || y < 0 || x >= width() || y >= height() || std::hypot(dx, dy) * res > p_.range_max ||
        !free(x, y) || seen(x, y))
      {
        continue;
      }
      sx += dx;
      sy += dy;
      ++count;
    }
  }
  return {count * res * res, std::atan2(sy, sx)};
}

nav_msgs::msg::OccupancyGrid CoverageGrid::to_msg() const
{
  nav_msgs::msg::OccupancyGrid m;
  m.header = map_.header;
  m.info = map_.info;
  m.data.resize(map_.data.size());
  for (size_t i = 0; i < map_.data.size(); ++i) {
    const int v = map_.data[i];
    m.data[i] = v >= p_.occupied_from ? 100 : (seen_[i] && v >= 0 && v < p_.free_below) ? 0 : -1;
  }
  return m;
}

size_t CoverageGrid::seen_cells() const
{
  return static_cast<size_t>(std::count(seen_.begin(), seen_.end(), 1));
}

// ---- CoverageMap ---------------------------------------------------------------------------------------------

CoverageMap::CoverageMap(rclcpp::Node & node, const std::string & map_frame)
: node_(node), map_frame_(map_frame)
{
  CoverageParams p;
  p.half_fov = node_.declare_parameter("coverage.half_fov_deg", p.half_fov * 180.0 / M_PI) * M_PI / 180.0;
  p.range_min = node_.declare_parameter("coverage.range_min", p.range_min);
  p.range_max = node_.declare_parameter("coverage.range_max", p.range_max);
  p.self_radius = node_.declare_parameter("coverage.self_radius", p.self_radius);
  p.free_below = static_cast<int>(node_.declare_parameter("coverage.free_below", static_cast<int64_t>(p.free_below)));
  p.occupied_from =
    static_cast<int>(node_.declare_parameter("coverage.occupied_from", static_cast<int64_t>(p.occupied_from)));
  p.min_frontier = node_.declare_parameter("coverage.min_frontier", p.min_frontier);
  p.gain = node_.declare_parameter("coverage.gain", p.gain);
  p.standoff = node_.declare_parameter("coverage.standoff", p.standoff);
  p.skip_radius = node_.declare_parameter("coverage.skip_radius", p.skip_radius);
  grid_ = CoverageGrid(p);
  const auto map_topic = node_.declare_parameter("coverage.map_topic", std::string("/map"));
  const auto out_topic = node_.declare_parameter("coverage.topic", std::string("/coverage"));

  map_sub_ = node_.create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](nav_msgs::msg::OccupancyGrid::ConstSharedPtr m) {grid_.set_map(*m);});
  coverage_pub_ = node_.create_publisher<nav_msgs::msg::OccupancyGrid>(
    out_topic, rclcpp::QoS(1).reliable().transient_local());
  publish_timer_ = node_.create_wall_timer(std::chrono::seconds(1), [this]() {
      if (grid_.has_map()) {
        auto m = grid_.to_msg();
        m.header.stamp = node_.now();
        coverage_pub_->publish(m);
      }
    });
}

void CoverageMap::add_view(const geometry_msgs::msg::TransformStamped & map_from_camera)
{
  const auto & t = map_from_camera.transform.translation;
  grid_.mark_view(t.x, t.y, camera_heading(map_from_camera));
}

void CoverageMap::skip(const Pose2D & goal)
{
  RCLCPP_WARN(node_.get_logger(), "frontier goal (%.2f, %.2f) unreachable: skipped", goal.x, goal.y);
  grid_.skip(goal);
}

}  // namespace logicat_mission
