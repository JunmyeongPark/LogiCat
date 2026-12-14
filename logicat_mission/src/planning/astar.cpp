#include "logicat_mission/planning/astar.hpp"

#include <algorithm>
#include <optional>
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
  // prefer_clearance: extra cost factor of a cell closer than that to an obstacle (0 when off or clear).
  const double pad = grid.drive_padding();
  const bool prefer = p.prefer_clearance > pad + 1e-6 && p.clearance_weight > 0.0;
  const auto clearance_cost = [&](int cx, int cy) {
      if (!prefer) {
        return 0.0;
      }
      const double c = grid.clearance_cell(cx, cy);
      if (c >= p.prefer_clearance) {
        return 0.0;
      }
      return p.clearance_weight * std::min(1.0, (p.prefer_clearance - c) / (p.prefer_clearance - pad));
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
      const double ng = g[cur] + (diagonal ? std::sqrt(2.0) : 1.0) * (1.0 + clearance_cost(nx, ny));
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
  const auto cell_of = [&](const Pose2D & q, int & cx, int & cy) {return grid.to_cell(q.x, q.y, cx, cy);};
  const auto pose_ok = [&](const Pose2D & q) {
      int cx = 0;
      int cy = 0;
      return cell_of(q, cx, cy) && passable(cx, cy);
    };
  bool smoothed = false;
  if (p.smooth && cells.size() > 2) {
    // The corner points as driven: the start pose, cell centres, the goal pose.
    std::vector<Pose2D> pts(cells.size());
    pts.front() = start;
    pts.back() = goal;
    for (size_t i = 1; i + 1 < cells.size(); ++i) {
      grid.to_world(static_cast<int>(cells[i] % w), static_cast<int>(cells[i] / w), pts[i].x, pts[i].y);
    }
    // Straight line between two of them over passable cells only, sampled every quarter cell in the map frame (the
    // poses below lie on it; the re-check looks at the cell of each pose, 2026-12-11 seed 1).
    // With prefer_clearance the line also keeps at least the clearance of the cells it replaces (up to
    // prefer_clearance): a shortcut must not pull the path back onto the padding A* kept it off.
    const auto cell_clear = [&](size_t k) {
        return grid.clearance_cell(static_cast<int>(cells[k] % w), static_cast<int>(cells[k] / w));
      };
    const auto line_ok = [&](size_t ia, size_t ib) {
        const Pose2D & a = pts[ia];
        const Pose2D & b = pts[ib];
        const double len = std::hypot(b.x - a.x, b.y - a.y);
        const int n = std::max(1, static_cast<int>(std::ceil(len / (0.25 * res_m))));
        for (int k = 1; k < n; ++k) {
          const double t = static_cast<double>(k) / n;
          const Pose2D q{a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, 0.0};
          if (!pose_ok(q)) {
            return false;
          }
          // The cell this point replaces (same fraction along): keep its clearance, up to prefer_clearance, less half
          // a cell (cell centres vs points between them).
          const size_t kc = ia + static_cast<size_t>(std::lround(t * static_cast<double>(ib - ia)));
          const double need = prefer ? std::min(p.prefer_clearance, cell_clear(kc)) - 0.5 * res_m : -1.0;
          int cx = 0;
          int cy = 0;
          if (need > 0.0 && cell_of(q, cx, cy) && grid.clearance_cell(cx, cy) < need &&
            std::hypot(q.x - start.x, q.y - start.y) > p.start_escape)
          {
            return false;
          }
        }
        return true;
      };
    std::vector<Pose2D> corners{pts.front()};
    for (size_t i = 0; i + 1 < pts.size(); ) {
      size_t j = pts.size() - 1;
      while (j > i + 1 && !line_ok(i, j)) {
        --j;
      }
      corners.push_back(pts[j]);
      i = j;
    }
    // One pose per cell size along each segment.
    std::vector<Pose2D> out{start};
    for (size_t i = 0; i + 1 < corners.size(); ++i) {
      const double dx = corners[i + 1].x - corners[i].x;
      const double dy = corners[i + 1].y - corners[i].y;
      const int n = std::max(1, static_cast<int>(std::ceil(std::hypot(dx, dy) / res_m - 1e-9)));
      for (int k = 1; k <= n; ++k) {
        out.push_back(Pose2D{corners[i].x + dx * k / n, corners[i].y + dy * k / n, 0.0});
      }
    }
    // Every pose on a passable cell, or keep the cell path (the sampling above can still graze a corner cell).
    smoothed = std::all_of(out.begin() + 1, out.end(), pose_ok);
    if (smoothed) {
      res.poses = std::move(out);
    }
  }
  if (!smoothed) {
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

double approach_lead_for(const ObstacleGrid & grid, const Pose2D & goal, double lead_min, double lead_max,
  double step)
{
  if (lead_max <= lead_min + 1e-9 || step <= 0.0) {
    return lead_min;
  }
  const double c = std::cos(goal.yaw);
  const double s = std::sin(goal.yaw);
  std::optional<double> drive;
  for (double d = lead_min; d <= lead_max + 1e-9; d += step) {
    const double x = goal.x - d * c;
    const double y = goal.y - d * s;
    if (!grid.drive_free(x, y)) {
      continue;
    }
    if (grid.rotate_free(x, y)) {
      return d;
    }
    if (!drive) {
      drive = d;
    }
  }
  return drive.value_or(lead_min);
}

}  // namespace logicat_mission
