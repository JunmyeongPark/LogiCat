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
    hits_.assign(static_cast<size_t>(w_) * h_, 0);
    driven_.assign(static_cast<size_t>(w_) * h_, 0);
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
        auto & h = hits_[idx(x, y)];
        const double d = std::hypot(x - x0, y - y0) * p_.resolution;
        if (h < 0xffff && d <= p_.persist_range) {
          ++h;
        }
      }
      return;
    }
    if (in(x, y) && lidar_[idx(x, y)]) {
      const bool persisted = p_.persist_hits > 0 && hits_[idx(x, y)] >= p_.persist_hits;
      // a persisted cell counts only beams within persist_range of the sensor (the LiDAR's useful range, as for its
      // hits): a far beam with a pose error must not open a bin front
      const bool trusted = !persisted || std::hypot(x - x0, y - y0) * p_.resolution <= p_.persist_range;
      // a persisted cell is cleared only after persist_clear_passes beams through it with no hit in between (0 = never)
      const int need = persisted ? p_.persist_clear_passes : p_.clear_passes;
      if (trusted && need > 0 && passes_[idx(x, y)] < 255 && ++passes_[idx(x, y)] >= need) {
        lidar_[idx(x, y)] = 0;
        passes_[idx(x, y)] = 0;
        if (persisted) {
          hits_[idx(x, y)] = 0;   // starts over: it has to be hit persist_hits times again to stay
        }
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

std::vector<std::pair<double, double>> ObstacleGrid::lidar_points_near(double x, double y, double radius,
  int min_hits) const
{
  std::vector<std::pair<double, double>> out;
  int cx, cy;
  if (!has_map() || !to_cell(x, y, cx, cy)) {
    return out;
  }
  const int r = static_cast<int>(std::ceil(radius / p_.resolution));
  for (int dy = -r; dy <= r; ++dy) {
    for (int dx = -r; dx <= r; ++dx) {
      const int nx = cx + dx;
      const int ny = cy + dy;
      if (!in(nx, ny) || !lidar_[idx(nx, ny)] || map_[idx(nx, ny)] ||
        (min_hits > 0 && (hits_.empty() || hits_[idx(nx, ny)] < min_hits)))
      {
        continue;
      }
      double wx, wy;
      to_world(nx, ny, wx, wy);
      if (std::hypot(wx - x, wy - y) <= radius) {
        out.emplace_back(wx, wy);
      }
    }
  }
  return out;
}

void ObstacleGrid::set_lidar_ignore(const std::vector<std::pair<double, double>> & xy, double radius)
{
  lidar_ignore_xy_ = xy;
  lidar_ignore_r_ = radius;
}

std::vector<std::pair<double, double>> ObstacleGrid::small_lidar_blobs(double max_size, int min_cells,
  double wall_gap) const
{
  std::vector<std::pair<double, double>> out;
  if (!has_map()) {
    return out;
  }
  const int g = static_cast<int>(std::ceil(wall_gap / p_.resolution));
  const auto near_wall = [&](int cx, int cy) {
      for (int dy = -g; dy <= g; ++dy) {
        for (int dx = -g; dx <= g; ++dx) {
          if (in(cx + dx, cy + dy) && map_[idx(cx + dx, cy + dy)]) {
            return true;
          }
        }
      }
      return false;
    };
  std::vector<uint8_t> done(lidar_.size(), 0);
  for (int cy = 0; cy < h_; ++cy) {
    for (int cx = 0; cx < w_; ++cx) {
      if (!lidar_[idx(cx, cy)] || done[idx(cx, cy)]) {
        continue;
      }
      std::vector<std::pair<int, int>> cells;
      std::vector<std::pair<int, int>> stack{{cx, cy}};
      done[idx(cx, cy)] = 1;
      bool touches_wall = false;
      while (!stack.empty()) {
        const auto [x, y] = stack.back();
        stack.pop_back();
        cells.emplace_back(x, y);
        touches_wall = touches_wall || near_wall(x, y);
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            const int nx = x + dx;
            const int ny = y + dy;
            if (in(nx, ny) && lidar_[idx(nx, ny)] && !done[idx(nx, ny)]) {
              done[idx(nx, ny)] = 1;
              stack.emplace_back(nx, ny);
            }
          }
        }
      }
      if (touches_wall || static_cast<int>(cells.size()) < min_cells) {
        continue;
      }
      int x0 = cells[0].first, x1 = x0, y0 = cells[0].second, y1 = y0;
      double sx = 0.0, sy = 0.0;
      for (const auto & [x, y] : cells) {
        x0 = std::min(x0, x);
        x1 = std::max(x1, x);
        y0 = std::min(y0, y);
        y1 = std::max(y1, y);
        double wx, wy;
        to_world(x, y, wx, wy);
        sx += wx;
        sy += wy;
      }
      if (std::hypot(x1 - x0, y1 - y0) * p_.resolution > max_size) {
        continue;   // a partition or a bin front, not one object
      }
      out.emplace_back(sx / cells.size(), sy / cells.size());
    }
  }
  return out;
}

void ObstacleGrid::mark_driven(const Pose2D & pose, double back, double front, double half_width)
{
  if (!has_map()) {
    return;
  }
  if (driven_.size() != static_cast<size_t>(w_) * h_) {
    driven_.assign(static_cast<size_t>(w_) * h_, 0);
  }
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  const double step = 0.5 * p_.resolution;
  for (double f = -back; f <= front + 1e-9; f += step) {
    for (double l = -half_width; l <= half_width + 1e-9; l += step) {
      int cx, cy;
      if (to_cell(pose.x + c * f - s * l, pose.y + s * f + c * l, cx, cy)) {
        driven_[idx(cx, cy)] = 1;
      }
    }
  }
}

bool ObstacleGrid::driven(double x, double y) const
{
  int cx, cy;
  return to_cell(x, y, cx, cy) && !driven_.empty() && driven_[idx(cx, cy)];
}

void ObstacleGrid::set_unseen(std::function<bool(double, double)> unseen, double margin)
{
  unseen_fn_ = std::move(unseen);
  unseen_margin_ = std::max(0.0, margin);
}

void ObstacleGrid::update()
{
  if (!has_map()) {
    return;
  }
  const size_t n = static_cast<size_t>(w_) * h_;
  camera_.assign(n, 0);
  ignore_.assign(n, 0);
  if (lidar_ignore_r_ > 0.0) {
    const int ri = static_cast<int>(std::ceil(lidar_ignore_r_ / p_.resolution));
    for (const auto & [x, y] : lidar_ignore_xy_) {
      int cx, cy;
      to_cell(x, y, cx, cy);
      for (int dy = -ri; dy <= ri; ++dy) {
        for (int dx = -ri; dx <= ri; ++dx) {
          double wx, wy;
          to_world(cx + dx, cy + dy, wx, wy);
          if (in(cx + dx, cy + dy) && std::hypot(wx - x, wy - y) <= lidar_ignore_r_ + 0.5 * p_.resolution) {
            ignore_[idx(cx + dx, cy + dy)] = 1;
          }
        }
      }
    }
  }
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
  unseen_.assign(n, 0);
  if (unseen_fn_) {
    std::vector<uint8_t> raw(n, 0);
    for (int cy = 0; cy < h_; ++cy) {
      for (int cx = 0; cx < w_; ++cx) {
        double wx, wy;
        to_world(cx, cy, wx, wy);
        raw[idx(cx, cy)] = !map_[idx(cx, cy)] && unseen_fn_(wx, wy);
      }
    }
    const int rm = static_cast<int>(std::ceil(unseen_margin_ / p_.resolution - 1e-9));
    for (int cy = 0; cy < h_; ++cy) {
      for (int cx = 0; cx < w_; ++cx) {
        if (!raw[idx(cx, cy)]) {
          continue;
        }
        for (int dy = -rm; dy <= rm; ++dy) {
          for (int dx = -rm; dx <= rm; ++dx) {
            if (in(cx + dx, cy + dy) && std::hypot(dx, dy) * p_.resolution <= unseen_margin_ + 1e-9) {
              unseen_[idx(cx + dx, cy + dy)] = 1;
            }
          }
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
      return map_[i] || (lidar_[i] && !ignore_[i]) || camera_[i];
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
  return in(cx, cy) && !dist_.empty() && dist_[idx(cx, cy)] >= p_.drive_padding &&
         (unseen_.empty() || !unseen_[idx(cx, cy)]) &&
         (!driven_only_ || (!driven_.empty() && driven_[idx(cx, cy)]));
}

bool ObstacleGrid::rotate_free_cell(int cx, int cy) const
{
  return in(cx, cy) && !dist_.empty() && dist_[idx(cx, cy)] >= p_.rotate_padding &&
         (unseen_.empty() || !unseen_[idx(cx, cy)]) &&
         (!driven_only_ || (!driven_.empty() && driven_[idx(cx, cy)]));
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
        (lidar_[idx(cx, cy)] && (ignore_.empty() || !ignore_[idx(cx, cy)])) || (with_objects && !camera_.empty() && camera_[idx(cx, cy)]))
      {
        return false;
      }
    }
  }
  return true;
}

bool ObstacleGrid::map_near(double x, double y, double radius) const
{
  if (!has_map()) {
    return false;
  }
  const int n = static_cast<int>(std::ceil(radius / p_.resolution)) + 1;
  int cx0, cy0;
  if (!to_cell(x, y, cx0, cy0)) {
    return true;   // off the map: outside the walls
  }
  for (int cy = std::max(cy0 - n, 0); cy <= std::min(cy0 + n, h_ - 1); ++cy) {
    for (int cx = std::max(cx0 - n, 0); cx <= std::min(cx0 + n, w_ - 1); ++cx) {
      double wx, wy;
      to_world(cx, cy, wx, wy);
      if (map_[idx(cx, cy)] && std::hypot(wx - x, wy - y) <= radius + 0.5 * p_.resolution) {
        return true;
      }
    }
  }
  return false;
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
  const double reach = p_.object_radius + p_.drive_padding;
  const int rr = static_cast<int>(std::ceil(reach / p_.resolution));
  for (const auto & [x, y] : ignored_) {
    const int ccx = static_cast<int>(std::floor((x - ox_) / p_.resolution));
    const int ccy = static_cast<int>(std::floor((y - oy_) / p_.resolution));
    for (int dy = -rr; dy <= rr; ++dy) {
      for (int dx = -rr; dx <= rr; ++dx) {
        const int cx = ccx + dx;
        const int cy = ccy + dy;
        if (!in(cx, cy) || m.data[idx(cx, cy)] >= 99) {
          continue;
        }
        const double wx = ox_ + (cx + 0.5) * p_.resolution;
        const double wy = oy_ + (cy + 0.5) * p_.resolution;
        if (std::hypot(wx - x, wy - y) <= reach) {
          m.data[idx(cx, cy)] = 99;   // padding ignored for now (the target)
        }
      }
    }
  }
  return m;
}

}  // namespace logicat_mission
