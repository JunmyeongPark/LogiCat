#include "logicat_mission/planning/coverage.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <queue>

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

// The robot stands here: nothing to find under its footprint (the camera cannot see it).
void CoverageGrid::mark_footprint(const Pose2D & robot)
{
  if (!has_map()) {
    return;
  }
  const double step = map_.info.resolution * 0.5;
  const double c = std::cos(robot.yaw);
  const double s = std::sin(robot.yaw);
  for (double fx = -p_.footprint_back; fx <= p_.footprint_front + 1e-9; fx += step) {
    for (double fy = -p_.footprint_half_width; fy <= p_.footprint_half_width + 1e-9; fy += step) {
      int cx, cy;
      if (cell(robot.x + c * fx - s * fy, robot.y + s * fx + c * fy, cx, cy) && free(cx, cy)) {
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
      const auto [area, yaw] = unseen_around(fi % w, fi / w);
      if (area <= 0.0) {
        continue;
      }
      // Stand back from the frontier, facing it, where the robot fits on seen floor. Facing the unseen floor
      // first, then turned up to 90 deg either way; between min_standoff (the camera's nearest view) and
      // standoff. No such place: not a goal.
      std::optional<Pose2D> goal;
      for (double off : {0.0, 0.5, -0.5, 1.0, -1.0, 1.57, -1.57}) {
        const double dir = yaw + off;
        for (double back = p_.standoff; back >= p_.min_standoff - 1e-9 && !goal; back -= res) {
          int gx, gy;
          if (cell(fx - back * std::cos(dir), fy - back * std::sin(dir), gx, gy) && fits(wx(gx), wy(gy), dir)) {
            goal = Pose2D{wx(gx), wy(gy), dir};
          }
        }
        if (goal) {
          break;
        }
      }
      if (!goal) {
        continue;
      }
      bool skipped = false;
      for (const auto & s : skipped_) {
        skipped = skipped || std::hypot(s.x - goal->x, s.y - goal->y) < p_.skip_radius;
      }
      if (skipped) {
        continue;
      }
      const double cost = std::hypot(goal->x - robot.x, goal->y - robot.y) - p_.gain * area / p_.range_max;
      if (cost < best_cost) {
        best_cost = cost;
        best = goal;
      }
    }
  }
  return best;
}

// The footprint (plus margin) at this pose covers only free cells: no wall, box or unknown cell. The front half
// of the footprint must lie on floor the camera has seen, and goal_seen_fraction of all of it: an unseen object
// there would be under the robot (floor objects are below the LiDAR, so Nav2 does not know them).
bool CoverageGrid::fits(double x, double y, double yaw) const
{
  const double step = map_.info.resolution * 0.5;
  const double m = p_.footprint_margin;
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  size_t inside = 0, seen_inside = 0;
  for (double fx = -p_.footprint_back - m; fx <= p_.footprint_front + m + 1e-9; fx += step) {
    for (double fy = -p_.footprint_half_width - m; fy <= p_.footprint_half_width + m + 1e-9; fy += step) {
      int cx, cy;
      if (!cell(x + c * fx - s * fy, y + s * fx + c * fy, cx, cy) || !free(cx, cy)) {
        return false;
      }
      if (fx < -p_.footprint_back || fx > p_.footprint_front || std::abs(fy) > p_.footprint_half_width) {
        continue;
      }
      ++inside;
      const bool is_seen = seen(cx, cy);
      seen_inside += is_seen;
      if (fx >= 0.0 && !is_seen) {  // the front half meets the floor first: it must have been seen
        return false;
      }
    }
  }
  return inside > 0 && seen_inside >= p_.goal_seen_fraction * inside;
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

std::vector<std::pair<double, double>> CoverageGrid::static_path(
  const Pose2D & from, const Pose2D & to, double inflation, double goal_radius) const
{
  std::vector<std::pair<double, double>> out;
  int sx, sy, gx, gy;
  if (!cell(from.x, from.y, sx, sy) || !cell(to.x, to.y, gx, gy)) {
    return out;
  }
  const int w = width();
  const int h = height();
  const double res = map_.info.resolution;
  // Distance to the nearest non-free cell, capped at `inflation` (brushfire).
  std::vector<double> dist(map_.data.size(), std::numeric_limits<double>::max());
  std::deque<int> open;
  for (int i = 0; i < w * h; ++i) {
    if (!free(i % w, i / w)) {
      dist[i] = 0.0;
      open.push_back(i);
    }
  }
  while (!open.empty()) {
    const int i = open.front();
    open.pop_front();
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int x = i % w + dx;
        const int y = i / w + dy;
        if ((!dx && !dy) || x < 0 || y < 0 || x >= w || y >= h) {
          continue;
        }
        const int j = y * w + x;
        const double d = dist[i] + std::hypot(dx, dy) * res;
        if (d < dist[j] && d <= inflation + res) {
          dist[j] = d;
          open.push_back(j);
        }
      }
    }
  }
  const auto passable = [&](int x, int y) {
      const double wxx = wx(x), wyy = wy(y);
      const double need = std::hypot(wxx - to.x, wyy - to.y) < goal_radius ? 0.10 : inflation;
      return free(x, y) && dist[y * w + x] >= need;
    };
  std::vector<double> g(map_.data.size(), std::numeric_limits<double>::max());
  std::vector<int> parent(map_.data.size(), -1);
  using Q = std::pair<double, int>;
  std::priority_queue<Q, std::vector<Q>, std::greater<Q>> pq;
  const int s = sy * w + sx;
  const int t = gy * w + gx;
  g[s] = 0.0;
  pq.push({0.0, s});
  while (!pq.empty()) {
    const auto [f, i] = pq.top();
    pq.pop();
    if (i == t) {
      break;
    }
    if (f > g[i] + std::hypot(i % w - gx, i / w - gy) * res + 1e-9) {
      continue;
    }
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        const int x = i % w + dx;
        const int y = i / w + dy;
        if ((!dx && !dy) || x < 0 || y < 0 || x >= w || y >= h) {
          continue;
        }
        // The start may lie in the inflation (next to a wall after a retreat): let the robot leave it.
        if (!passable(x, y) && !(free(x, y) && std::hypot(x - sx, y - sy) * res <= 0.15)) {
          continue;
        }
        const int j = y * w + x;
        const double ng = g[i] + std::hypot(dx, dy) * res;
        if (ng < g[j]) {
          g[j] = ng;
          parent[j] = i;
          pq.push({ng + std::hypot(x - gx, y - gy) * res, j});
        }
      }
    }
  }
  if (s != t && parent[t] < 0) {
    return out;
  }
  for (int i = t; i >= 0; i = parent[i]) {
    out.emplace_back(wx(i % w), wy(i / w));
    if (i == s) {
      break;
    }
  }
  std::reverse(out.begin(), out.end());
  return out;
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

CoverageMap::CoverageMap(rclcpp::Node & node, RobotState & robot)
: node_(node), robot_(robot)
{
  CoverageParams p;
  p.half_fov = node_.declare_parameter("coverage.half_fov_deg", p.half_fov * 180.0 / M_PI) * M_PI / 180.0;
  p.range_min = node_.declare_parameter("coverage.range_min", p.range_min);
  p.range_max = node_.declare_parameter("coverage.range_max", p.range_max);
  p.free_below = static_cast<int>(node_.declare_parameter("coverage.free_below", static_cast<int64_t>(p.free_below)));
  p.occupied_from =
    static_cast<int>(node_.declare_parameter("coverage.occupied_from", static_cast<int64_t>(p.occupied_from)));
  p.min_frontier = node_.declare_parameter("coverage.min_frontier", p.min_frontier);
  p.gain = node_.declare_parameter("coverage.gain", p.gain);
  p.standoff = node_.declare_parameter("coverage.standoff", p.standoff);
  p.min_standoff = node_.declare_parameter("coverage.min_standoff", p.min_standoff);
  p.goal_seen_fraction = node_.declare_parameter("coverage.goal_seen_fraction", p.goal_seen_fraction);
  p.skip_radius = node_.declare_parameter("coverage.skip_radius", p.skip_radius);
  p.footprint_back = node_.declare_parameter("coverage.footprint_back", p.footprint_back);
  p.footprint_front = node_.declare_parameter("coverage.footprint_front", p.footprint_front);
  p.footprint_half_width = node_.declare_parameter("coverage.footprint_half_width", p.footprint_half_width);
  p.footprint_margin = node_.declare_parameter("coverage.footprint_margin", p.footprint_margin);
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
  if (const auto r = robot_.pose()) {
    grid_.mark_footprint(*r);
  }
}

void CoverageMap::skip(const Pose2D & goal)
{
  RCLCPP_WARN(node_.get_logger(), "frontier goal (%.2f, %.2f) unreachable: skipped", goal.x, goal.y);
  grid_.skip(goal);
}

}  // namespace logicat_mission
