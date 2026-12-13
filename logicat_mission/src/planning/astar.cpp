#include "logicat_mission/planning/astar.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace logicat_mission
{

double path_length(const std::vector<Pose2D> & poses)
{
  double len = 0.0;
  for (size_t i = 1; i < poses.size(); ++i) {
    len += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
  }
  return len;
}

AStarResult plan_astar(const ObstacleGrid & grid, const Pose2D & start, const Pose2D & goal, const AStarParams & p)
{
  AStarResult res;
  if (!grid.has_map()) {
    res.error = plan_error::kNoMap;
    res.detail = "no map";
    return res;
  }
  int sx, sy, gx, gy;
  if (!grid.to_cell(start.x, start.y, sx, sy)) {
    res.error = plan_error::kStartOutsideMap;
    res.detail = "start outside the map";
    return res;
  }
  if (!grid.to_cell(goal.x, goal.y, gx, gy)) {
    res.error = plan_error::kGoalOutsideMap;
    res.detail = "goal outside the map";
    return res;
  }
  if (grid.lethal_cell(sx, sy)) {
    res.error = plan_error::kStartOccupied;
    res.detail = "start on an obstacle cell";
    return res;
  }
  if (!grid.drive_free_cell(gx, gy)) {
    res.error = plan_error::kGoalOccupied;
    res.detail = "goal inside the drive padding";
    return res;
  }

  const int w = grid.width();
  const int h = grid.height();
  const double res_m = grid.resolution();
  const auto passable = [&](int cx, int cy) {
      if (grid.drive_free_cell(cx, cy)) {
        return true;
      }
      if (grid.lethal_cell(cx, cy)) {
        return false;
      }
      return std::hypot(cx - sx, cy - sy) * res_m <= p.start_escape;
    };
  const size_t n = static_cast<size_t>(w) * h;
  const auto id = [w](int cx, int cy) {return static_cast<size_t>(cy) * w + cx;};
  std::vector<double> g(n, std::numeric_limits<double>::infinity());
  std::vector<int64_t> parent(n, -1);
  std::vector<uint8_t> closed(n, 0);
  const auto heuristic = [&](int cx, int cy) {   // octile
      const double dx = std::abs(cx - gx);
      const double dy = std::abs(cy - gy);
      return (dx + dy) + (std::sqrt(2.0) - 2.0) * std::min(dx, dy);
    };
  using Item = std::pair<double, size_t>;
  std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open;
  g[id(sx, sy)] = 0.0;
  open.push({heuristic(sx, sy), id(sx, sy)});
  const int dxs[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  const int dys[8] = {0, 0, 1, -1, 1, -1, 1, -1};
  bool reached = false;
  while (!open.empty()) {
    const size_t cur = open.top().second;
    open.pop();
    if (closed[cur]) {
      continue;
    }
    closed[cur] = 1;
    const int cx = static_cast<int>(cur % w);
    const int cy = static_cast<int>(cur / w);
    if (cx == gx && cy == gy) {
      reached = true;
      break;
    }
    for (int k = 0; k < 8; ++k) {
      const int nx = cx + dxs[k];
      const int ny = cy + dys[k];
      if (nx < 0 || ny < 0 || nx >= w || ny >= h || closed[id(nx, ny)] || !passable(nx, ny)) {
        continue;
      }
      const bool diagonal = k >= 4;
      if (diagonal && (!passable(cx + dxs[k], cy) || !passable(cx, cy + dys[k]))) {
        continue;   // no corner cutting
      }
      const double ng = g[cur] + (diagonal ? std::sqrt(2.0) : 1.0);
      if (ng < g[id(nx, ny)]) {
        g[id(nx, ny)] = ng;
        parent[id(nx, ny)] = static_cast<int64_t>(cur);
        open.push({ng + heuristic(nx, ny), id(nx, ny)});
      }
    }
  }
  if (!reached) {
    res.error = plan_error::kNoValidPath;
    res.detail = "no path on the drive grid";
    return res;
  }
  std::vector<size_t> cells;
  for (int64_t c = static_cast<int64_t>(id(gx, gy)); c >= 0; c = parent[static_cast<size_t>(c)]) {
    cells.push_back(static_cast<size_t>(c));
  }
  std::reverse(cells.begin(), cells.end());
  res.poses.reserve(cells.size() + 1);
  res.poses.push_back(start);
  for (size_t i = 1; i + 1 < cells.size(); ++i) {
    Pose2D q;
    grid.to_world(static_cast<int>(cells[i] % w), static_cast<int>(cells[i] / w), q.x, q.y);
    res.poses.push_back(q);
  }
  if (std::hypot(goal.x - start.x, goal.y - start.y) > 1e-9 || res.poses.size() == 1) {
    res.poses.push_back(goal);
  }
  for (size_t i = 0; i + 1 < res.poses.size(); ++i) {
    const double dx = res.poses[i + 1].x - res.poses[i].x;
    const double dy = res.poses[i + 1].y - res.poses[i].y;
    res.poses[i].yaw = std::hypot(dx, dy) > 1e-9 ? std::atan2(dy, dx) : (i > 0 ? res.poses[i - 1].yaw : start.yaw);
  }
  res.poses.back().yaw = goal.yaw;
  res.found = true;
  return res;
}

bool open_without_lidar(const ObstacleGrid & grid, const Pose2D & start, const Pose2D & goal, double skip_start,
  const AStarParams & p)
{
  if (!grid.has_map() || grid.lidar_cells() == 0) {
    return false;   // nothing only the LiDAR sees: the way is shut by the map or the objects
  }
  ObstacleGrid g = grid;
  g.clear_lidar();
  g.update();
  const auto r = plan_astar(g, start, goal, p);
  if (!r.found) {
    return false;
  }
  double along = 0.0;
  for (size_t i = 1; i < r.poses.size(); ++i) {
    along += std::hypot(r.poses[i].x - r.poses[i - 1].x, r.poses[i].y - r.poses[i - 1].y);
    if (along >= skip_start && !g.drive_free(r.poses[i].x, r.poses[i].y)) {
      return false;
    }
  }
  return true;
}

}  // namespace logicat_mission
