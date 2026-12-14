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

double CoverageGrid::reach_of(const std::vector<std::pair<double, double>> & v)
{
  double r = 0.0;
  for (const auto & [f, l] : v) {
    r = std::max(r, std::hypot(f, l));
  }
  return r;
}

double CoverageGrid::reach() const
{
  const double r = reach_of(p_.view);
  return r > 0.0 ? r : 1.0;
}

// Inside the view polygon (any simple polygon) and at least view_margin from its edges.
bool CoverageGrid::in_view(double f, double l, ViewPolygon poly, double extra_margin) const
{
  const auto & v = polygon(poly);
  if (v.size() < 3) {
    return false;
  }
  bool inside = false;
  double edge = std::numeric_limits<double>::max();
  for (size_t i = 0, j = v.size() - 1; i < v.size(); j = i++) {
    const auto [fi, li] = v[i];
    const auto [fj, lj] = v[j];
    if ((li > l) != (lj > l) && f < (fj - fi) * (l - li) / (lj - li) + fi) {
      inside = !inside;
    }
    const double df = fj - fi, dl = lj - li;
    const double len2 = df * df + dl * dl;
    const double t = len2 > 0.0 ? std::clamp(((f - fi) * df + (l - li) * dl) / len2, 0.0, 1.0) : 0.0;
    edge = std::min(edge, std::hypot(f - (fi + t * df), l - (li + t * dl)));
  }
  return inside && edge >= p_.view_margin + extra_margin;
}

bool CoverageGrid::visible(double x, double y, double heading, ViewPolygon poly, double px, double py, double margin,
  double max_range) const
{
  if (!has_map()) {
    return false;
  }
  const double dx = px - x;
  const double dy = py - y;
  if (std::hypot(dx, dy) > max_range) {
    return false;
  }
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  return in_view(c * dx + s * dy, -s * dx + c * dy, poly, margin) && line_of_sight(x, y, px, py);
}

// Walls, boxes and unknown cells block the view (boxes are lower than the camera, but what is behind them close
// to the floor is hidden).
bool CoverageGrid::line_of_sight(double x0, double y0, double x1, double y1) const
{
  const double d = std::hypot(x1 - x0, y1 - y0);
  const double step = map_.info.resolution * 0.5;
  for (double r = 0.0; r < d; r += step) {
    int cx, cy;
    if (!cell(x0 + (x1 - x0) * r / d, y0 + (y1 - y0) * r / d, cx, cy)) {
      return false;
    }
    const int v = value(cx, cy);
    if (v < 0 || v >= p_.occupied_from) {
      return false;
    }
  }
  return true;
}

void CoverageGrid::mark_view(double x, double y, double heading, ViewPolygon poly)
{
  if (!has_map() || !has_view(poly)) {
    return;
  }
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  const double r = std::max(reach(), reach_of(polygon(poly)));
  int x0, y0, x1, y1;
  cell(x - r, y - r, x0, y0);
  cell(x + r, y + r, x1, y1);
  x0 = std::max(x0, 0);
  y0 = std::max(y0, 0);
  x1 = std::min(x1, width() - 1);
  y1 = std::min(y1, height() - 1);
  for (int cy = y0; cy <= y1; ++cy) {
    for (int cx = x0; cx <= x1; ++cx) {
      if (!free(cx, cy) || seen(cx, cy)) {
        continue;
      }
      const double dx = wx(cx) - x;
      const double dy = wy(cy) - y;
      if (in_view(c * dx + s * dy, -s * dx + c * dy, poly) && line_of_sight(x, y, wx(cx), wy(cy))) {
        seen_[cy * width() + cx] = 1;
      }
    }
  }
}

double CoverageGrid::unseen_in_view(double x, double y, double heading, ViewPolygon poly) const
{
  if (!has_map() || !has_view(poly)) {
    return 0.0;
  }
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  const double r = std::max(reach(), reach_of(polygon(poly)));
  int x0, y0, x1, y1;
  cell(x - r, y - r, x0, y0);
  cell(x + r, y + r, x1, y1);
  x0 = std::max(x0, 0);
  y0 = std::max(y0, 0);
  x1 = std::min(x1, width() - 1);
  y1 = std::min(y1, height() - 1);
  size_t n = 0;
  for (int cy = y0; cy <= y1; ++cy) {
    for (int cx = x0; cx <= x1; ++cx) {
      if (!free(cx, cy) || seen(cx, cy)) {
        continue;
      }
      const double dx = wx(cx) - x;
      const double dy = wy(cy) - y;
      if (in_view(c * dx + s * dy, -s * dx + c * dy, poly) && line_of_sight(x, y, wx(cx), wy(cy))) {
        ++n;
      }
    }
  }
  return static_cast<double>(n) * map_.info.resolution * map_.info.resolution;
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

// Every cell whose centre lies in the circle loses its "seen" mark. Walls and boxes stay 100 in to_msg() (the map
// value decides), unknown cells -1; clearing their mark too keeps a cell that turns free later from counting as seen.
void CoverageGrid::forget_seen(double x, double y, double radius, int32_t object_id)
{
  forgotten_.push_back(ForgottenArea{x, y, radius, object_id});
  // A goal looking at this floor stands within radius + standoff of the centre; a visited goal blocks new ones
  // within skip_radius of it. Those visits saw the floor before the object may have moved there.
  const double clear = radius + p_.standoff + p_.skip_radius;
  visited_.erase(
    std::remove_if(visited_.begin(), visited_.end(),
    [x, y, clear](const Pose2D & g) {return std::hypot(g.x - x, g.y - y) < clear;}),
    visited_.end());
  if (!has_map() || radius <= 0.0) {
    return;
  }
  int x0, y0, x1, y1;
  cell(x - radius, y - radius, x0, y0);
  cell(x + radius, y + radius, x1, y1);
  x0 = std::max(x0, 0);
  y0 = std::max(y0, 0);
  x1 = std::min(x1, width() - 1);
  y1 = std::min(y1, height() - 1);
  for (int cy = y0; cy <= y1; ++cy) {
    for (int cx = x0; cx <= x1; ++cx) {
      if (std::hypot(wx(cx) - x, wy(cy) - y) <= radius) {
        seen_[cy * width() + cx] = 0;
      }
    }
  }
}

void CoverageGrid::unmark_seen(double x, double y, double radius)
{
  if (!has_map() || radius <= 0.0) {
    return;
  }
  int x0, y0, x1, y1;
  cell(x - radius, y - radius, x0, y0);
  cell(x + radius, y + radius, x1, y1);
  x0 = std::max(x0, 0);
  y0 = std::max(y0, 0);
  x1 = std::min(x1, width() - 1);
  y1 = std::min(y1, height() - 1);
  for (int cy = y0; cy <= y1; ++cy) {
    for (int cx = x0; cx <= x1; ++cx) {
      if (std::hypot(wx(cx) - x, wy(cy) - y) <= radius) {
        seen_[cy * width() + cx] = 0;
      }
    }
  }
}

void CoverageGrid::skip(const Pose2D & goal, FrontierSkip why)
{
  (why == FrontierSkip::Visited ? visited_ : unreachable_).push_back(goal);
}

// The forgotten circle (lost object) this cell lies on, within one cell; nullptr if none.
const ForgottenArea * CoverageGrid::forgotten_area_at(int cx, int cy) const
{
  const double res = map_.info.resolution;
  for (const auto & a : forgotten_) {
    if (std::hypot(wx(cx) - a.x, wy(cy) - a.y) <= a.radius + res) {
      return &a;
    }
  }
  return nullptr;
}

void CoverageGrid::object_found(int32_t object_id)
{
  if (object_id < 0) {
    return;
  }
  forgotten_.erase(
    std::remove_if(forgotten_.begin(), forgotten_.end(),
    [object_id](const ForgottenArea & a) {return a.object_id == object_id;}),
    forgotten_.end());
}

ViewPolygon view_polygon_for(
  const std::vector<double> & joints, const std::vector<double> & observe_pose,
  const std::vector<double> & drive_view_pose, double tolerance)
{
  const auto in_pose = [&joints, tolerance](const std::vector<double> & pose) {
      if (joints.size() < 4 || pose.size() < 4) {
        return false;
      }
      for (size_t i = 1; i < 4; ++i) {
        if (std::abs(joints[i] - pose[i]) > tolerance) {
          return false;
        }
      }
      return true;
    };
  if (in_pose(observe_pose)) {
    return ViewPolygon::Observe;
  }
  if (in_pose(drive_view_pose)) {
    return ViewPolygon::Drive;
  }
  return ViewPolygon::None;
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
  // Clusters (8-connected), ranked by cost; clusters on forgotten floor (a lost object may lie there) first.
  std::vector<uint8_t> visited(map_.data.size(), 0);
  std::optional<Pose2D> best, best_forgotten;
  double best_cost = std::numeric_limits<double>::max();
  double best_forgotten_cost = std::numeric_limits<double>::max();
  // Unreachable goals block every goal near them; visited ones only the goals that look the same way from no deeper.
  const auto near_any = [this](const std::vector<Pose2D> & goals, const Pose2D & g, bool visited) {
      for (const auto & s : goals) {
        if (std::hypot(s.x - g.x, s.y - g.y) >= p_.skip_radius) {
          continue;
        }
        if (!visited) {
          return true;
        }
        const bool same_way = std::abs(std::remainder(s.yaw - g.yaw, 2.0 * M_PI)) < p_.visited_turn;
        const double ahead = (g.x - s.x) * std::cos(s.yaw) + (g.y - s.y) * std::sin(s.yaw);
        if (same_way && ahead < p_.visited_advance) {
          return true;
        }
      }
      return false;
    };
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
    bool forgotten = false;
    for (size_t k = 0; k < cluster.size() && !forgotten && !forgotten_.empty(); ++k) {
      forgotten = forgotten_area_at(cluster[k] % w, cluster[k] / w) != nullptr;
    }
    if (!forgotten && cluster.size() * res < p_.min_frontier) {
      continue;
    }
    // A frontier often wraps around the seen area, so its centroid can lie inside it. Score frontier cells
    // instead: unseen floor within range_max in front of them (what a scan from there would add).
    const size_t stride = std::max<size_t>(1, static_cast<size_t>(std::round(0.1 / res)));
    for (size_t k = 0; k < cluster.size(); k += stride) {
      const int fi = cluster[k];
      const double fx = wx(fi % w);
      const double fy = wy(fi / w);
      auto [area, yaw] = unseen_around(fi % w, fi / w);
      if (area <= 0.0) {
        continue;
      }
      // On forgotten floor, face the circle where the object may lie: other unseen floor within reach would
      // turn the goal away from it.
      if (const auto * a = forgotten ? forgotten_area_at(fi % w, fi / w) : nullptr) {
        if (std::hypot(a->x - fx, a->y - fy) > 1e-6) {
          yaw = std::atan2(a->y - fy, a->x - fx);
        }
      }
      // Stand back from the frontier, facing it, where the robot fits on seen floor. Facing the unseen floor
      // first, then turned up to 90 deg either way; between min_standoff (the camera's nearest view) and
      // standoff. No such place: not a goal.
      std::optional<Pose2D> goal;
      // scan_reach: start from the heading it arrives with (robot -> frontier), turned only into the scan's reach
      double face = yaw;
      if (p_.scan_reach > 0.0 && std::hypot(fx - robot.x, fy - robot.y) > 1e-3) {
        const double arrive = std::atan2(fy - robot.y, fx - robot.x);
        face = yaw + std::clamp(std::remainder(arrive - yaw, 2.0 * M_PI), -p_.scan_reach, p_.scan_reach);
      }
      for (double off : {0.0, 0.5, -0.5, 1.0, -1.0, 1.57, -1.57}) {
        const double dir = face + off;
        const int n_back = static_cast<int>(std::floor((p_.standoff - p_.min_standoff) / res + 1e-9));
        for (int k = 0; k <= n_back && !goal; ++k) {
          const double back = p_.standoff_near_first ? p_.min_standoff + k * res : p_.standoff - k * res;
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
      if (near_any(unreachable_, *goal, false) || near_any(visited_, *goal, true)) {
        continue;
      }
      double cost = std::hypot(goal->x - robot.x, goal->y - robot.y) - p_.gain * area / reach();
      if (p_.turn_weight > 0.0) {
        // body rotation: to the way there at the start, then from that way to the goal heading
        const double way = std::hypot(goal->x - robot.x, goal->y - robot.y) > 0.05 ?
          std::atan2(goal->y - robot.y, goal->x - robot.x) : robot.yaw;
        cost += p_.turn_weight * (std::abs(std::remainder(way - robot.yaw, 2.0 * M_PI)) +
          std::abs(std::remainder(goal->yaw - way, 2.0 * M_PI)));
      }
      auto & b = forgotten ? best_forgotten : best;
      auto & bc = forgotten ? best_forgotten_cost : best_cost;
      if (cost < bc) {
        bc = cost;
        b = goal;
      }
    }
  }
  return best_forgotten ? best_forgotten : best;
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
  if (inside == 0 || seen_inside < p_.goal_seen_fraction * inside) {
    return false;
  }
  // The centre keeps goal_clearance from walls and boxes (the planner's inscribed check of the goal).
  const double r = p_.goal_clearance;
  for (double dx = -r; dx <= r + 1e-9; dx += step) {
    for (double dy = -r; dy <= r + 1e-9; dy += step) {
      int cx, cy;
      if (std::hypot(dx, dy) <= r && (!cell(x + dx, y + dy, cx, cy) || value(cx, cy) >= p_.occupied_from)) {
        return false;
      }
    }
  }
  return true;
}

bool CoverageGrid::footprint_clear(const Pose2D & pose, double margin) const
{
  if (!has_map()) {
    return true;
  }
  const double step = map_.info.resolution * 0.5;
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  for (double fx = -p_.footprint_back - margin; fx <= p_.footprint_front + margin + 1e-9; fx += step) {
    for (double fy = -p_.footprint_half_width - margin; fy <= p_.footprint_half_width + margin + 1e-9; fy += step) {
      int cx, cy;
      if (!cell(pose.x + c * fx - s * fy, pose.y + s * fx + c * fy, cx, cy) || value(cx, cy) >= p_.occupied_from) {
        return false;
      }
    }
  }
  return true;
}

// Unseen free floor within reach of a cell: area [m^2] and the direction of its centre.
std::pair<double, double> CoverageGrid::unseen_around(int cx, int cy) const
{
  const double res = map_.info.resolution;
  const double r = reach();
  const int n = static_cast<int>(std::ceil(r / res));
  double sx = 0.0, sy = 0.0;
  size_t count = 0;
  for (int dy = -n; dy <= n; ++dy) {
    for (int dx = -n; dx <= n; ++dx) {
      const int x = cx + dx;
      const int y = cy + dy;
      if (x < 0 || y < 0 || x >= width() || y >= height() || std::hypot(dx, dy) * res > r ||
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
  std::vector<double> flat;
  for (const auto & [f, l] : p.view) {
    flat.push_back(f);
    flat.push_back(l);
  }
  flat = node_.declare_parameter("coverage.view_polygon", flat);
  p.view.clear();
  for (size_t i = 0; i + 1 < flat.size(); i += 2) {
    p.view.emplace_back(flat[i], flat[i + 1]);
  }
  flat = node_.declare_parameter("coverage.high_view_polygon", std::vector<double>{});
  for (size_t i = 0; i + 1 < flat.size(); i += 2) {
    p.high_view.emplace_back(flat[i], flat[i + 1]);
  }
  p.view_margin = node_.declare_parameter("coverage.view_margin", p.view_margin);
  p.free_below = static_cast<int>(node_.declare_parameter("coverage.free_below", static_cast<int64_t>(p.free_below)));
  p.occupied_from =
    static_cast<int>(node_.declare_parameter("coverage.occupied_from", static_cast<int64_t>(p.occupied_from)));
  p.min_frontier = node_.declare_parameter("coverage.min_frontier", p.min_frontier);
  p.gain = node_.declare_parameter("coverage.gain", p.gain);
  p.standoff = node_.declare_parameter("coverage.standoff", p.standoff);
  p.scan_reach = node_.declare_parameter("coverage.scan_reach_deg", p.scan_reach * 180.0 / M_PI) * M_PI / 180.0;
  p.turn_weight = node_.declare_parameter("coverage.turn_weight", p.turn_weight);
  p.min_standoff = node_.declare_parameter("coverage.min_standoff", p.min_standoff);
  p.standoff_near_first = node_.declare_parameter("coverage.standoff_near_first", p.standoff_near_first);
  p.goal_seen_fraction = node_.declare_parameter("coverage.goal_seen_fraction", p.goal_seen_fraction);
  p.skip_radius = node_.declare_parameter("coverage.skip_radius", p.skip_radius);
  p.visited_turn = node_.declare_parameter("coverage.visited_turn_deg", p.visited_turn * 180.0 / M_PI) * M_PI / 180.0;
  p.goal_clearance = node_.declare_parameter("coverage.goal_clearance", p.goal_clearance);
  p.visited_advance = node_.declare_parameter("coverage.visited_advance", p.visited_advance);
  p.footprint_back = node_.declare_parameter("coverage.footprint_back", p.footprint_back);
  p.footprint_front = node_.declare_parameter("coverage.footprint_front", p.footprint_front);
  p.footprint_half_width = node_.declare_parameter("coverage.footprint_half_width", p.footprint_half_width);
  p.footprint_margin = node_.declare_parameter("coverage.footprint_margin", p.footprint_margin);
  footprint_margin_ = node_.declare_parameter("coverage.clear_margin", footprint_margin_);
  drive_view_pose_ = node_.declare_parameter("coverage.drive_view_pose", drive_view_pose_);
  pose_tolerance_ = node_.declare_parameter("coverage.pose_tolerance", pose_tolerance_);
  grid_ = CoverageGrid(p);
  map_topic_ = node_.declare_parameter("coverage.map_topic", map_topic_);
  topic_ = node_.declare_parameter("coverage.topic", topic_);
}

void CoverageMap::add_view(const geometry_msgs::msg::TransformStamped & map_from_camera, bool drive)
{
  add_view(map_from_camera, drive ? ViewPolygon::Drive : ViewPolygon::Observe);
}

void CoverageMap::add_view(const geometry_msgs::msg::TransformStamped & map_from_camera, ViewPolygon poly)
{
  const auto & t = map_from_camera.transform.translation;
  grid_.mark_view(t.x, t.y, camera_heading(map_from_camera), poly);
  last_view_ = LastView{t.x, t.y, camera_heading(map_from_camera), poly};
  if (const auto r = robot_.pose()) {
    grid_.mark_footprint(*r);
  }
}

void CoverageMap::skip(const Pose2D & goal, FrontierSkip why)
{
  if (why == FrontierSkip::Visited) {
    RCLCPP_INFO(node_.get_logger(), "frontier goal (%.2f, %.2f, %.0f deg) visited: not offered again facing that way",
      goal.x, goal.y, goal.yaw * 180.0 / M_PI);
  } else {
    RCLCPP_WARN(node_.get_logger(), "frontier goal (%.2f, %.2f) unreachable: skipped", goal.x, goal.y);
  }
  grid_.skip(goal, why);
}

void CoverageMap::forget_seen(double x, double y, double radius, int32_t object_id)
{
  const size_t before = grid_.seen_cells();
  grid_.forget_seen(x, y, radius, object_id);
  RCLCPP_INFO(node_.get_logger(), "coverage: object %d may lie within %.2f m of (%.2f, %.2f): %zu seen cells forgotten",
    object_id, radius, x, y, before - grid_.seen_cells());
}

bool CoverageMap::visible_now(double px, double py, double margin, double max_range, double & cam_x,
  double & cam_y) const
{
  if (!last_view_) {
    return false;
  }
  cam_x = last_view_->x;
  cam_y = last_view_->y;
  return grid_.visible(last_view_->x, last_view_->y, last_view_->heading, last_view_->poly, px, py, margin, max_range);
}

}  // namespace logicat_mission
