#include "logicat_mission/planning/turn_clearance.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace logicat_mission
{

namespace
{
Pose2D along(const Pose2D & r, double s)
{
  return Pose2D{r.x + s * std::cos(r.yaw), r.y + s * std::sin(r.yaw), r.yaw};
}

// Object centre in the robot frame: (ahead, left).
std::pair<double, double> local(const Pose2D & r, const ClearanceObject & o)
{
  const double dx = o.x - r.x;
  const double dy = o.y - r.y;
  const double c = std::cos(r.yaw);
  const double s = std::sin(r.yaw);
  return {c * dx + s * dy, -s * dx + c * dy};
}

double distance(const Pose2D & r, const ClearanceObject & o)
{
  return std::hypot(o.x - r.x, o.y - r.y);
}

// The object (its radius included) overlaps the footprint at this pose.
bool touches(const Pose2D & r, const ClearanceObject & o, const TurnClearanceParams & p)
{
  const auto [f, l] = local(r, o);
  return f > -p.footprint_back - p.object_radius && f < p.footprint_front + p.object_radius &&
         std::abs(l) < p.footprint_half_width + p.object_radius;
}

bool clear_of(const Pose2D & r, const std::vector<ClearanceObject> & objects, const TurnClearanceParams & p)
{
  for (const auto & o : objects) {
    if (distance(r, o) < p.radius) {
      return false;
    }
  }
  return true;
}

// Drive straight by s (negative: backward) at r's heading: the footprint stays off walls and boxes and runs into
// no object it did not already touch at the start.
bool straight_ok(
  const Pose2D & r, double s, const std::vector<ClearanceObject> & objects, const PoseFree & free,
  const TurnClearanceParams & p)
{
  const int n = std::max(1, static_cast<int>(std::ceil(std::abs(s) / p.step)));
  // Backing out of an overlap (e.g. right after placing, the front over the bin on the map): the way back is the way
  // the robot came in, so poses still overlapping are passed until the first free one; after that all must be free.
  bool escaping = s < 0.0 && free && !free(r);
  for (int k = 1; k <= n; ++k) {
    const Pose2D q = along(r, s * k / n);
    if (free && !free(q)) {
      if (escaping) {
        continue;
      }
      return false;
    }
    escaping = false;
    for (const auto & o : objects) {
      if (touches(q, o, p) && !touches(r, o, p)) {
        return false;
      }
    }
  }
  return true;
}

// Shortest straight move that takes an object at (f, l) in the robot frame out of the circle of radius R.
double exit_forward(double f, double l, double r)
{
  return std::abs(l) >= r ? 0.0 : std::max(0.0, f + std::sqrt(r * r - l * l));
}

double exit_backward(double f, double l, double r)
{
  return std::abs(l) >= r ? 0.0 : std::max(0.0, std::sqrt(r * r - l * l) - f);
}

}  // namespace

bool footprint_touches(const Pose2D & r, const ClearanceObject & o, const TurnClearanceParams & p)
{
  return touches(r, o, p);
}

PoseFree free_of_objects(
  PoseFree free, std::vector<ClearanceObject> objects, int32_t skip_id, const TurnClearanceParams & p)
{
  return [free = std::move(free), objects = std::move(objects), skip_id, p](const Pose2D & q) {
           if (free && !free(q)) {
             return false;
           }
           for (const auto & o : objects) {
             if ((skip_id < 0 || o.id != skip_id) && touches(q, o, p)) {
               return false;
             }
           }
           return true;
         };
}

std::optional<Pose2D> goal_room_to_turn(
  const Pose2D & goal, const std::vector<ClearanceObject> & objects, const PoseFree & free,
  const TurnClearanceParams & p)
{
  const auto tc = turn_clearance(goal, objects, -1, false, free, p);
  switch (tc.move) {
    case ClearMove::None: return goal;
    case ClearMove::Forward: return along(goal, tc.distance);
    case ClearMove::Backward: return along(goal, -tc.distance);
    default: return std::nullopt;
  }
}

bool can_turn_around(const Pose2D & r, const PoseFree & free)
{
  if (!free) {
    return true;
  }
  for (double side : {1.0, -1.0}) {
    bool ok = true;
    for (int k = 1; k <= 8 && ok; ++k) {
      ok = free(Pose2D{r.x, r.y, r.yaw + side * M_PI * k / 8.0});
    }
    if (ok) {
      return true;
    }
  }
  return false;
}

const char * clear_move_name(ClearMove m)
{
  switch (m) {
    case ClearMove::Forward: return "forward";
    case ClearMove::Backward: return "backward";
    case ClearMove::PutDown: return "put down";
    case ClearMove::Blocked: return "blocked";
    default: return "none";
  }
}

TurnClearance turn_clearance(
  const Pose2D & robot, const std::vector<ClearanceObject> & objects, int32_t target_id, bool may_put_down,
  const PoseFree & free, const TurnClearanceParams & p)
{
  TurnClearance out;
  std::vector<ClearanceObject> counted;
  for (const auto & o : objects) {
    if (o.id == target_id && target_id >= 0 && !p.count_target) {
      const auto [f, l] = local(robot, o);
      if (f > 0.0 && std::abs(l) < p.footprint_half_width + p.object_radius) {
        continue;  // straight ahead: the robot drives at it
      }
    }
    counted.push_back(o);
  }
  double fwd = 0.0;
  double back = 0.0;
  out.object_distance = p.radius;
  for (const auto & o : counted) {
    const double d = distance(robot, o);
    if (d >= p.radius) {
      continue;
    }
    if (d < out.object_distance) {
      out.object_distance = d;
      out.object_id = o.id;
    }
    const auto [f, l] = local(robot, o);
    fwd = std::max(fwd, exit_forward(f, l, p.radius));
    back = std::max(back, exit_backward(f, l, p.radius));
  }
  if (out.object_id < 0) {
    out.object_distance = 0.0;
    return out;  // None
  }
  fwd += p.extra;
  back += p.extra;
  // 1. Forward: room ahead, the object behind or beside.
  if (fwd <= p.max_forward && straight_ok(robot, fwd, counted, free, p) && clear_of(along(robot, fwd), counted, p)) {
    out.move = ClearMove::Forward;
    out.distance = fwd;
    return out;
  }
  const bool back_ok = back <= p.max_backward && straight_ok(robot, -back, counted, free, p) &&
    clear_of(along(robot, -back), counted, p);
  if (p.put_down_last && back_ok) {   // backing up first, the put-down only when that is impossible too
    out.move = ClearMove::Backward;
    out.distance = back;
    return out;
  }
  // 2. No room ahead, holding: back up, put it down behind, back away from it.
  if (may_put_down) {
    if (const auto b = put_down_backup(robot, counted, free, p)) {
      out.move = ClearMove::PutDown;
      out.distance = *b;
      return out;
    }
  }
  // 3. Backward along the way it came.
  if (back_ok) {
    out.move = ClearMove::Backward;
    out.distance = back;
    return out;
  }
  out.move = ClearMove::Blocked;
  return out;
}

std::optional<double> put_down_backup(
  const Pose2D & robot, const std::vector<ClearanceObject> & objects, const PoseFree & free,
  const TurnClearanceParams & p)
{
  for (double b = 0.0; b <= p.max_backward + 1e-9; b += p.step) {
    if (b > 0.0 && !straight_ok(robot, -b, objects, free, p)) {
      return std::nullopt;  // farther back is blocked too
    }
    const Pose2D p1 = along(robot, -b);
    if (!clear_of(p1, objects, p) || !can_turn_around(p1, free)) {
      continue;
    }
    // Turned around, the put-down point lies drop_ahead ahead: on the way it came, under its old footprint.
    const Pose2D turned{p1.x, p1.y, p1.yaw + M_PI};
    const ClearanceObject drop{-1, p1.x - p.drop_ahead * std::cos(p1.yaw), p1.y - p.drop_ahead * std::sin(p1.yaw)};
    bool drop_free = true;
    for (const auto & o : objects) {
      drop_free = drop_free && std::hypot(o.x - drop.x, o.y - drop.y) >= 2.0 * p.object_radius;
    }
    if (!drop_free || !straight_ok(turned, -p.retreat, objects, free, p)) {
      continue;
    }
    // After the retreat the next plan turns again: the put-down object and the others outside the circle.
    auto with_drop = objects;
    with_drop.push_back(drop);
    if (clear_of(along(turned, -p.retreat), with_drop, p)) {
      return b;
    }
  }
  return std::nullopt;
}

TurnClearance turn_room_on_map(
  const Pose2D & robot, const std::vector<ClearanceObject> & objects, const PoseFree & free,
  const TurnClearanceParams & p)
{
  TurnClearance out;
  if (!free || can_turn_around(robot, free)) {
    return out;  // None
  }
  // Shortest s (sign: direction) up to `limit` along which the robot drives straight and then can turn.
  const auto search = [&](double sign, double limit) -> std::optional<double> {
      for (double d = p.step; d <= limit + 1e-9; d += p.step) {
        if (!straight_ok(robot, sign * d, objects, free, p)) {
          return std::nullopt;  // farther is blocked too
        }
        const Pose2D q = along(robot, sign * d);
        if (can_turn_around(q, free) && clear_of(q, objects, p)) {
          const double more = std::min(limit, d + p.extra);
          const Pose2D q2 = along(robot, sign * more);
          const bool more_ok = straight_ok(robot, sign * more, objects, free, p) && can_turn_around(q2, free) &&
            clear_of(q2, objects, p);
          return more_ok ? more : d;
        }
      }
      return std::nullopt;
    };
  if (const auto d = search(1.0, p.max_forward)) {
    out.move = ClearMove::Forward;
    out.distance = *d;
  } else if (const auto b = search(-1.0, p.max_backward)) {
    out.move = ClearMove::Backward;
    out.distance = *b;
  } else {
    out.move = ClearMove::Blocked;
  }
  return out;
}

std::optional<double> approach_heading(
  double ox, double oy, double wanted, double near, double far, const PoseFree & free, double max_turn,
  double step, double sample)
{
  if (!free) {
    return wanted;
  }
  const int n = std::max(1, static_cast<int>(std::ceil((far - near) / sample)));
  const auto fits = [&](double yaw) {
      const double c = std::cos(yaw);
      const double s = std::sin(yaw);
      for (int k = 0; k <= n; ++k) {
        const double d = near + (far - near) * k / n;
        if (!free(Pose2D{ox - d * c, oy - d * s, yaw})) {
          return false;
        }
      }
      return true;
    };
  const int turns = step > 0.0 ? static_cast<int>(std::floor(max_turn / step + 1e-9)) : 0;
  for (int k = 0; k <= turns; ++k) {
    for (double side : {1.0, -1.0}) {
      const double yaw = std::remainder(wanted + side * k * step, 2.0 * M_PI);
      if (fits(yaw)) {
        return yaw;
      }
      if (k == 0) {
        break;
      }
    }
  }
  return std::nullopt;
}

std::optional<std::vector<Pose2D>> straight_approach(
  const Pose2D & robot, const Pose2D & goal, double lead, const std::vector<ClearanceObject> & objects,
  int32_t target_id, const PoseFree & free, const TurnClearanceParams & p, double max_length)
{
  const Pose2D pre{goal.x - lead * std::cos(goal.yaw), goal.y - lead * std::sin(goal.yaw), goal.yaw};
  const double len = std::hypot(pre.x - robot.x, pre.y - robot.y);
  if (len > max_length) {
    return std::nullopt;
  }
  std::vector<ClearanceObject> others;
  for (const auto & o : objects) {
    if (o.id != target_id || target_id < 0) {
      others.push_back(o);
    }
  }
  const auto ok = [&](const Pose2D & q) {
      if (free && !free(q)) {
        return false;
      }
      for (const auto & o : others) {
        if (touches(q, o, p) && !touches(robot, o, p)) {
          return false;
        }
      }
      return true;
    };
  // Turn on the spot from yaw a to b (the shorter way) at (x, y).
  const auto turn_ok = [&](double x, double y, double a, double b) {
      const double d = std::remainder(b - a, 2.0 * M_PI);
      const int n = std::max(1, static_cast<int>(std::ceil(std::abs(d) / (10.0 * M_PI / 180.0))));
      for (int k = 1; k <= n; ++k) {
        if (!ok(Pose2D{x, y, a + d * k / n})) {
          return false;
        }
      }
      return true;
    };
  const double h = len > 1e-3 ? std::atan2(pre.y - robot.y, pre.x - robot.x) : goal.yaw;
  std::vector<Pose2D> poses;
  if (!turn_ok(robot.x, robot.y, robot.yaw, h)) {
    return std::nullopt;
  }
  const auto line = [&](const Pose2D & from, const Pose2D & to, double yaw, bool first) {
      const double l = std::hypot(to.x - from.x, to.y - from.y);
      const int n = std::max(1, static_cast<int>(std::ceil(l / p.step)));
      for (int k = first ? 0 : 1; k <= n; ++k) {
        const Pose2D q{from.x + (to.x - from.x) * k / n, from.y + (to.y - from.y) * k / n, yaw};
        if (k > 0 && !ok(q)) {
          return false;
        }
        poses.push_back(q);
      }
      return true;
    };
  if (!line(robot, pre, h, true) || !turn_ok(pre.x, pre.y, h, goal.yaw) || !line(pre, goal, goal.yaw, false)) {
    return std::nullopt;
  }
  return poses;
}

std::optional<std::vector<Pose2D>> reverse_out(
  const Pose2D & robot, const std::vector<Pose2D> & came, const std::vector<ClearanceObject> & objects,
  const PoseFree & free, const TurnClearanceParams & p, double max_length, double near)
{
  if (came.size() < 2 || std::hypot(came.back().x - robot.x, came.back().y - robot.y) > near) {
    return std::nullopt;
  }
  std::vector<Pose2D> out;
  bool escaping = free && !free(robot);
  double length = 0.0;
  Pose2D prev = robot;
  for (auto it = came.rbegin(); it != came.rend(); ++it) {
    const double step = std::hypot(it->x - prev.x, it->y - prev.y);
    // fill gaps longer than p.step so the footprint check does not jump over a wall end
    const int n = std::max(1, static_cast<int>(std::ceil(step / p.step)));
    for (int k = 1; k <= n; ++k) {
      const double t = static_cast<double>(k) / n;
      const Pose2D q{prev.x + (it->x - prev.x) * t, prev.y + (it->y - prev.y) * t,
        k == n ? it->yaw : prev.yaw + std::remainder(it->yaw - prev.yaw, 2.0 * M_PI) * t};
      if (free && !free(q)) {
        if (!escaping) {
          return std::nullopt;
        }
        continue;
      }
      escaping = false;
    }
    length += step;
    if (length > max_length + 1e-9) {
      return std::nullopt;
    }
    prev = *it;
    out.push_back(*it);
    if (length >= p.step && can_turn_around(*it, free) && clear_of(*it, objects, p)) {
      return out;
    }
  }
  return std::nullopt;
}

}  // namespace logicat_mission
