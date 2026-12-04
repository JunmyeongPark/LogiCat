// Where a lost object may lie now (pure logic, unit tested in test_coverage.cpp). The floor inside this circle counts
// as not seen again, so the camera looks there again (docs/coverage-invalidation-design.md 3).
#pragma once

#include <cmath>
#include <optional>
#include <utility>

#include "logicat_mission/state/mission_types.hpp"

namespace logicat_mission
{

struct LostAreaParams
{
  double pick_radius{0.25};      // C3: around its record (pushed on the approach, or recorded off)
  double carry_radius{0.30};     // G2: grip.lost_time 0.5 s x 0.26 m/s driving, plus rolling
  double carry_drop_x{0.10};     // G2: carry pose: the held object hangs 0.08 m ahead of base_link (FK), 0.29 m high
  double place_radius{0.30};     // L5, L6: around the release point at the bin
  double bin_distance{0.25};     // the robot stands this far from the bin centre, facing it (target_planner)
  double put_down_radius{0.25};  // put-down on the floor failed (X1, X4)
  double floor_x{0.16};          // put-down point ahead of base_link (place.floor_x)
};

struct LostArea
{
  double x{0.0};
  double y{0.0};
  double radius{0.0};
};

// robot: pose when the loss was reported; object: its recorded position (where it was expected). Nothing when the
// pose that decides the place is not known.
inline std::optional<LostArea> lost_area(
  LostCause cause, const std::optional<Pose2D> & robot, const std::optional<std::pair<double, double>> & object,
  const LostAreaParams & p)
{
  const auto ahead = [&robot](double d, double radius) -> std::optional<LostArea> {
      if (!robot) {
        return std::nullopt;
      }
      return LostArea{robot->x + d * std::cos(robot->yaw), robot->y + d * std::sin(robot->yaw), radius};
    };
  switch (cause) {
    case LostCause::PickNotFound:
      if (!object) {
        return std::nullopt;
      }
      return LostArea{object->first, object->second, p.pick_radius};
    case LostCause::DroppedCarrying:
      return ahead(p.carry_drop_x, p.carry_radius);   // its record is still where it was picked up
    case LostCause::PlaceMissed:
    case LostCause::DroppedAtPlace:
      return ahead(p.bin_distance, p.place_radius);   // the bin centre: release point over the bin opening
    case LostCause::PutDownFailed:
      return ahead(p.floor_x, p.put_down_radius);
  }
  return std::nullopt;
}

inline const char * lost_cause_name(LostCause c)
{
  switch (c) {
    case LostCause::PickNotFound: return "not found at pick";
    case LostCause::DroppedCarrying: return "dropped while carrying";
    case LostCause::PlaceMissed: return "fell outside the bin";
    case LostCause::DroppedAtPlace: return "dropped before the bin";
    case LostCause::PutDownFailed: return "put-down failed";
  }
  return "?";
}

}  // namespace logicat_mission
