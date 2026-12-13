#include "logicat_mission/planning/obstacle_grid.hpp"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <string>

namespace logicat_mission
{

ObstacleGrid::ObstacleGrid(GridParams p)
: p_(p) {}

void ObstacleGrid::set_params(const GridParams & p)
{
  const bool resize = p.resolution != p_.resolution;
  const bool movable = p.map_movable_max != p_.map_movable_max;
  p_ = p;
  if (resize) {
    w_ = h_ = 0;
  } else if (movable && has_map()) {
    find_movable();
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
  const auto old = map_;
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
  if (map_ != old || mclear_.size() != map_.size()) {   // a new map: what the LiDAR saw through no longer applies
    mclear_.assign(map_.size(), 0);
    mpass_.assign(map_.size(), 0);
    mscan_.assign(map_.size(), 0);
  }
  find_movable();
}

// Blobs of 8-connected map cells; a blob whose bounding box is at most map_movable_max on its longer side is movable.
void ObstacleGrid::find_movable()
{
  movable_.assign(map_.size(), 0);
  if (p_.map_movable_max <= 0.0) {
    std::fill(mclear_.begin(), mclear_.end(), 0);
    return;
  }
  std::vector<uint8_t> done(map_.size(), 0);
  std::vector<size_t> blob;
  std::deque<size_t> open;
  for (size_t start = 0; start < map_.size(); ++start) {
    if (!map_[start] || done[start]) {
      continue;
    }
    blob.clear();
    open.push_back(start);
    done[start] = 1;
    int x0 = w_, y0 = h_, x1 = -1, y1 = -1;
    while (!open.empty()) {
      const size_t i = open.front();
      open.pop_front();
      blob.push_back(i);
      const int cx = static_cast<int>(i % w_);
      const int cy = static_cast<int>(i / w_);
      x0 = std::min(x0, cx);
      x1 = std::max(x1, cx);
      y0 = std::min(y0, cy);
      y1 = std::max(y1, cy);
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (in(cx + dx, cy + dy) && map_[idx(cx + dx, cy + dy)] && !done[idx(cx + dx, cy + dy)]) {
            done[idx(cx + dx, cy + dy)] = 1;
            open.push_back(idx(cx + dx, cy + dy));
          }
        }
      }
    }
    const double side = std::max(x1 - x0 + 1, y1 - y0 + 1) * p_.resolution;
    const bool small = side <= p_.map_movable_max + 1e-9 && x0 > 0 && y0 > 0 && x1 < w_ - 1 && y1 < h_ - 1;
    for (const size_t i : blob) {
      movable_[i] = small ? 1 : 0;
      if (!small) {
        mclear_[i] = 0;
        mpass_[i] = 0;
      }
    }
  }
}

void ObstacleGrid::clear_lidar()
{
  std::fill(lidar_.begin(), lidar_.end(), 0);
  std::fill(passes_.begin(), passes_.end(), 0);
}

size_t ObstacleGrid::lidar_cells() const
{
  return static_cast<size_t>(std::count(lidar_.begin(), lidar_.end(), 1));
}

size_t ObstacleGrid::map_cleared_cells() const
{
  return static_cast<size_t>(std::count(mclear_.begin(), mclear_.end(), 1));
}

int ObstacleGrid::live_value(double x, double y, double half) const
{
  if (!has_map()) {
    return -128;
  }
  int ax, ay, bx, by;
  to_cell(x - half, y - half, ax, ay);
  to_cell(x + half, y + half, bx, by);
  for (int cy = std::max(ay, 0); cy <= std::min(by, h_ - 1); ++cy) {
    for (int cx = std::max(ax, 0); cx <= std::min(bx, w_ - 1); ++cx) {
      double wx, wy;
      to_world(cx, cy, wx, wy);
      if (lidar_[idx(cx, cy)] && std::fabs(wx - x) <= half + 1e-9 && std::fabs(wy - y) <= half + 1e-9) {
        return 100;
      }
    }
  }
  int cx, cy;
  if (to_cell(x, y, cx, cy) && map_cleared_cell(cx, cy)) {
    return 0;
  }
  return -128;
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
        if (map_[idx(x, y)]) {   // the box is (back) there
          mclear_[idx(x, y)] = 0;
          mpass_[idx(x, y)] = 0;
        }
      }
      return;
    }
    if (in(x, y) && p_.map_clear_passes > 0 && movable_[idx(x, y)] && !mclear_[idx(x, y)] &&
      mscan_[idx(x, y)] != scan_id_)
    {
      mscan_[idx(x, y)] = scan_id_;
      if (++mpass_[idx(x, y)] >= p_.map_clear_passes) {
        mclear_[idx(x, y)] = 1;   // beams went through: the box that was there when the map was made is gone
        mpass_[idx(x, y)] = 0;
      }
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
  ++scan_id_;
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
      return wall(i) || lidar_[i] || camera_[i];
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
      if (!to_cell(pose.x + c * fx - s * fy, pose.y + s * fx + c * fy, cx, cy) || wall(idx(cx, cy)) ||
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

bool ObstacleGrid::lidar_only_near(const Pose2D & pose, double back, double front, double half_width,
  double margin) const
{
  if (!has_map()) {
    return false;
  }
  const double step = p_.resolution * 0.5;
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  for (double fx = -back - margin; fx <= front + margin + 1e-9; fx += step) {
    for (double fy = -half_width - margin; fy <= half_width + margin + 1e-9; fy += step) {
      int cx, cy;
      if (!to_cell(pose.x + c * fx - s * fy, pose.y + s * fx + c * fy, cx, cy) || !lidar_[idx(cx, cy)]) {
        continue;
      }
      bool by_wall = false;
      for (int dy = -1; dy <= 1 && !by_wall; ++dy) {
        for (int dx = -1; dx <= 1 && !by_wall; ++dx) {
          by_wall = in(cx + dx, cy + dy) && wall(idx(cx + dx, cy + dy));
        }
      }
      if (!by_wall) {
        return true;
      }
    }
  }
  return false;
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
