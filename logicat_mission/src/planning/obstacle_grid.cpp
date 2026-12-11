#include "logicat_mission/planning/obstacle_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace logicat_mission
{

ObstacleGrid::ObstacleGrid(GridParams p)
: p_(p) {}

void ObstacleGrid::set_params(const GridParams & p)
{
  const bool resize = p.resolution != p_.resolution;
  p_ = p;
  if (resize) {
    w_ = h_ = 0;
  }
}

void ObstacleGrid::set_map(const nav_msgs::msg::OccupancyGrid & map)
{
  const double mres = map.info.resolution;
  if (mres <= 0.0 || map.info.width == 0 || map.info.height == 0) {
    return;
  }
  const int w = static_cast<int>(std::ceil(map.info.width * mres / p_.resolution - 1e-9));
  const int h = static_cast<int>(std::ceil(map.info.height * mres / p_.resolution - 1e-9));
  const double ox = map.info.origin.position.x;
  const double oy = map.info.origin.position.y;
  if (w != w_ || h != h_ || std::fabs(ox - ox_) > 1e-9 || std::fabs(oy - oy_) > 1e-9) {
    w_ = w;
    h_ = h;
    ox_ = ox;
    oy_ = oy;
    lidar_.assign(static_cast<size_t>(w_) * h_, 0);
    passes_.assign(static_cast<size_t>(w_) * h_, 0);
  }
  map_.assign(static_cast<size_t>(w_) * h_, 0);
  for (uint32_t my = 0; my < map.info.height; ++my) {
    for (uint32_t mx = 0; mx < map.info.width; ++mx) {
      const int8_t v = map.data[static_cast<size_t>(my) * map.info.width + mx];
      const bool wall = v >= p_.occupied_from || (v < 0 && p_.unknown_is_obstacle);
      if (!wall) {
        continue;
      }
      const int cx = static_cast<int>((mx + 0.5) * mres / p_.resolution);
      const int cy = static_cast<int>((my + 0.5) * mres / p_.resolution);
      if (in(cx, cy)) {
        map_[idx(cx, cy)] = 1;
      }
    }
  }
}

bool ObstacleGrid::to_cell(double x, double y, int & cx, int & cy) const
{
  cx = static_cast<int>(std::floor((x - ox_) / p_.resolution));
  cy = static_cast<int>(std::floor((y - oy_) / p_.resolution));
  return in(cx, cy);
}

void ObstacleGrid::to_world(int cx, int cy, double & x, double & y) const
{
  x = ox_ + (cx + 0.5) * p_.resolution;
  y = oy_ + (cy + 0.5) * p_.resolution;
}

// Bresenham from (x0, y0) to (x1, y1): cells passed count a clearing pass, the end cell is a hit if hit_at_end.
void ObstacleGrid::trace(int x0, int y0, int x1, int y1, bool hit_at_end)
{
  const int dx = std::abs(x1 - x0);
  const int dy = -std::abs(y1 - y0);
  const int sx = x0 < x1 ? 1 : -1;
  const int sy = y0 < y1 ? 1 : -1;
  int err = dx + dy;
  int x = x0;
  int y = y0;
  while (true) {
    const bool end = x == x1 && y == y1;
    if (end && hit_at_end) {
      if (in(x, y)) {
        lidar_[idx(x, y)] = 1;
        passes_[idx(x, y)] = 0;
      }
      return;
    }
    if (in(x, y) && lidar_[idx(x, y)]) {
      if (++passes_[idx(x, y)] >= p_.clear_passes) {
        lidar_[idx(x, y)] = 0;
        passes_[idx(x, y)] = 0;
      }
    }
    if (end) {
      return;
    }
    const int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y += sy;
    }
  }
}

void ObstacleGrid::add_scan(const Pose2D & sensor, double angle_min, double angle_increment,
  const std::vector<float> & ranges, double range_min, double range_max)
{
  if (!has_map()) {
    return;
  }
  int sx, sy;
  if (!to_cell(sensor.x, sensor.y, sx, sy)) {
    return;
  }
  const double max_r = std::min(p_.scan_max_range, range_max > 0.0 ? range_max : p_.scan_max_range);
  for (size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (std::isnan(r) || r < range_min) {
      continue;
    }
    const bool hit = std::isfinite(r) && r <= max_r;
    const double len = hit ? r : max_r;
    const double a = sensor.yaw + angle_min + static_cast<double>(i) * angle_increment;
    const double ex = sensor.x + len * std::cos(a);
    const double ey = sensor.y + len * std::sin(a);
    const int cx = static_cast<int>(std::floor((ex - ox_) / p_.resolution));
    const int cy = static_cast<int>(std::floor((ey - oy_) / p_.resolution));
    trace(sx, sy, cx, cy, hit);
  }
}

void ObstacleGrid::set_objects(const std::vector<std::pair<double, double>> & xy)
{
  objects_ = xy;
}

void ObstacleGrid::update()
{
  if (!has_map()) {
    return;
  }
  const size_t n = static_cast<size_t>(w_) * h_;
  camera_.assign(n, 0);
  const int rr = static_cast<int>(std::ceil(p_.object_radius / p_.resolution));
  for (const auto & [x, y] : objects_) {
    int cx, cy;
    to_cell(x, y, cx, cy);
    for (int dy = -rr; dy <= rr; ++dy) {
      for (int dx = -rr; dx <= rr; ++dx) {
        double wx, wy;
        to_world(cx + dx, cy + dy, wx, wy);
        if (in(cx + dx, cy + dy) && std::hypot(wx - x, wy - y) <= p_.object_radius + 0.5 * p_.resolution) {
          camera_[idx(cx + dx, cy + dy)] = 1;
        }
      }
    }
  }
  // Clearance: every obstacle cell on a border stamps a disc of distances (capped one cell past rotate_padding).
  const double cap = p_.rotate_padding + p_.resolution;
  dist_.assign(n, static_cast<float>(cap));
  const int rc = static_cast<int>(std::ceil(cap / p_.resolution));
  const auto obstacle = [this](int cx, int cy) {
      const size_t i = idx(cx, cy);
      return map_[i] || lidar_[i] || camera_[i];
    };
  for (int cy = 0; cy < h_; ++cy) {
    for (int cx = 0; cx < w_; ++cx) {
      if (!obstacle(cx, cy)) {
        continue;
      }
      dist_[idx(cx, cy)] = 0.0f;
      const bool border = (cx == 0 || !obstacle(cx - 1, cy)) || (cx == w_ - 1 || !obstacle(cx + 1, cy)) ||
        (cy == 0 || !obstacle(cx, cy - 1)) || (cy == h_ - 1 || !obstacle(cx, cy + 1));
      if (!border) {
        continue;
      }
      for (int dy = -rc; dy <= rc; ++dy) {
        for (int dx = -rc; dx <= rc; ++dx) {
          const int x = cx + dx;
          const int y = cy + dy;
          if (!in(x, y)) {
            continue;
          }
          const float d = static_cast<float>(std::hypot(dx, dy) * p_.resolution);
          float & cur = dist_[idx(x, y)];
          cur = std::min(cur, d);
        }
      }
    }
  }
}

bool ObstacleGrid::lethal_cell(int cx, int cy) const
{
  return !in(cx, cy) || dist_.empty() || dist_[idx(cx, cy)] <= 0.0f;
}

bool ObstacleGrid::drive_free_cell(int cx, int cy) const
{
  return in(cx, cy) && !dist_.empty() && dist_[idx(cx, cy)] >= p_.drive_padding;
}

bool ObstacleGrid::rotate_free_cell(int cx, int cy) const
{
  return in(cx, cy) && !dist_.empty() && dist_[idx(cx, cy)] >= p_.rotate_padding;
}

double ObstacleGrid::clearance_cell(int cx, int cy) const
{
  return in(cx, cy) && !dist_.empty() ? dist_[idx(cx, cy)] : 0.0;
}

bool ObstacleGrid::drive_free(double x, double y) const
{
  int cx, cy;
  return to_cell(x, y, cx, cy) && drive_free_cell(cx, cy);
}

bool ObstacleGrid::rotate_free(double x, double y) const
{
  int cx, cy;
  return to_cell(x, y, cx, cy) && rotate_free_cell(cx, cy);
}

bool ObstacleGrid::lethal(double x, double y) const
{
  int cx, cy;
  return !to_cell(x, y, cx, cy) || lethal_cell(cx, cy);
}

bool ObstacleGrid::footprint_clear(const Pose2D & pose, double back, double front, double half_width,
  double margin, bool with_objects) const
{
  if (!has_map()) {
    return true;
  }
  const double step = p_.resolution * 0.5;
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  for (double fx = -back - margin; fx <= front + margin + 1e-9; fx += step) {
    for (double fy = -half_width - margin; fy <= half_width + margin + 1e-9; fy += step) {
      int cx, cy;
      if (!to_cell(pose.x + c * fx - s * fy, pose.y + s * fx + c * fy, cx, cy) || map_[idx(cx, cy)] ||
        lidar_[idx(cx, cy)] || (with_objects && !camera_.empty() && camera_[idx(cx, cy)]))
      {
        return false;
      }
    }
  }
  return true;
}

bool ObstacleGrid::rear_clear(const Pose2D & pose, double back, double half_width, double rear_margin,
  double side_margin, bool with_objects, double strip) const
{
  // footprint_clear covers x in [-back' - margin, front' + margin]: here [-back - rear_margin, -back + strip]
  return footprint_clear(pose, back + rear_margin, -back + strip, half_width + side_margin, 0.0, with_objects);
}

double ObstacleGrid::rear_room(const Pose2D & pose, double want, double back, double half_width,
  double rear_margin, double side_margin, bool with_objects) const
{
  if (want <= 0.0) {
    return 0.0;
  }
  if (!has_map()) {
    return want;
  }
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  const auto clear_at = [&](double d) {
      return rear_clear(Pose2D{pose.x - c * d, pose.y - s * d, pose.yaw}, back, half_width, rear_margin, side_margin,
               with_objects);
    };
  if (!clear_at(0.0)) {
    return 0.0;
  }
  const double step = 0.02;   // < strip + rear_margin: the checked strips overlap
  double ok = 0.0;
  for (double d = step; d < want + 1e-9; d += step) {
    if (!clear_at(d)) {
      return ok;
    }
    ok = d;
  }
  return clear_at(want) ? want : ok;
}

double ObstacleGrid::turn_angle(double yaw, double to_yaw, int side)
{
  double d = std::remainder(to_yaw - yaw, 2.0 * M_PI);   // [-pi, pi]
  if (side > 0 && d < 0.0) {
    d += 2.0 * M_PI;
  } else if (side < 0 && d > 0.0) {
    d -= 2.0 * M_PI;
  }
  return d;
}

bool ObstacleGrid::footprint_on_object(const Pose2D & pose, double back, double front, double half_width,
  double margin) const
{
  if (!has_map() || camera_.empty()) {
    return false;
  }
  const double step = p_.resolution * 0.5;
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  for (double fx = -back - margin; fx <= front + margin + 1e-9; fx += step) {
    for (double fy = -half_width - margin; fy <= half_width + margin + 1e-9; fy += step) {
      int cx, cy;
      if (to_cell(pose.x + c * fx - s * fy, pose.y + s * fx + c * fy, cx, cy) && camera_[idx(cx, cy)]) {
        return true;
      }
    }
  }
  return false;
}

bool ObstacleGrid::turn_sweeps_object(const Pose2D & pose, double to_yaw, int side, double back, double front,
  double half_width, double margin, double step) const
{
  if (!has_map() || camera_.empty()) {
    return false;
  }
  const double d = turn_angle(pose.yaw, to_yaw, side);
  const int n = std::max(1, static_cast<int>(std::ceil(std::abs(d) / std::max(step, 1e-3))));
  for (int k = 1; k <= n; ++k) {
    if (footprint_on_object(Pose2D{pose.x, pose.y, pose.yaw + d * k / n}, back, front, half_width, margin)) {
      return true;
    }
  }
  return false;
}

bool ObstacleGrid::turn_clear(const Pose2D & pose, double to_yaw, int side, double back, double front,
  double half_width, double margin, bool with_objects, double step) const
{
  if (!has_map()) {
    return true;
  }
  const double d = turn_angle(pose.yaw, to_yaw, side);
  const int n = std::max(1, static_cast<int>(std::ceil(std::abs(d) / std::max(step, 1e-3))));
  for (int k = 1; k <= n; ++k) {
    if (!footprint_clear(Pose2D{pose.x, pose.y, pose.yaw + d * k / n}, back, front, half_width, margin,
      with_objects))
    {
      return false;
    }
  }
  return true;
}

std::optional<size_t> ObstacleGrid::first_blocked(const std::vector<Pose2D> & poses, size_t from) const
{
  for (size_t i = from; i < poses.size(); ++i) {
    if (!drive_free(poses[i].x, poses[i].y)) {
      return i;
    }
  }
  return std::nullopt;
}

nav_msgs::msg::OccupancyGrid ObstacleGrid::to_msg(const std::string & frame) const
{
  nav_msgs::msg::OccupancyGrid m;
  m.header.frame_id = frame;
  m.info.resolution = static_cast<float>(p_.resolution);
  m.info.width = static_cast<uint32_t>(w_);
  m.info.height = static_cast<uint32_t>(h_);
  m.info.origin.position.x = ox_;
  m.info.origin.position.y = oy_;
  m.info.origin.orientation.w = 1.0;
  m.data.assign(static_cast<size_t>(w_) * h_, 0);
  for (int cy = 0; cy < h_; ++cy) {
    for (int cx = 0; cx < w_; ++cx) {
      m.data[idx(cx, cy)] = lethal_cell(cx, cy) ? 100 : !drive_free_cell(cx, cy) ? 70 :
        !rotate_free_cell(cx, cy) ? 30 : 0;
    }
  }
  return m;
}

}  // namespace logicat_mission
