// Unit tests of the room to turn before a plan (turn_clearance.hpp, docs/mission-flow.md "회전 여유").
// Robot at the origin facing +x unless said otherwise; default parameters (turning circle 0.33 m, footprint
// x -0.21..0.10, y +-0.158, object radius 0.05, 0.03 m beyond the shortest move).
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <vector>

#include "logicat_mission/planning/turn_clearance.hpp"

using namespace logicat_mission;

namespace
{
const Pose2D kRobot{0.0, 0.0, 0.0};
const PoseFree kOpen = [](const Pose2D &) {return true;};

double exit_back(double f, double l) {return std::sqrt(0.33 * 0.33 - l * l) - f + 0.03;}
double exit_fwd(double f, double l) {return f + std::sqrt(0.33 * 0.33 - l * l) + 0.03;}
}  // namespace

TEST(TurnClearance, nothing_within_the_circle_no_move)
{
  const auto t = turn_clearance(kRobot, {{1, 0.40, 0.10}, {2, -0.35, 0.0}}, -1, false, kOpen);
  EXPECT_EQ(t.move, ClearMove::None);
  EXPECT_EQ(t.object_id, -1);
}

TEST(TurnClearance, object_behind_with_room_ahead_drives_forward)
{
  const auto t = turn_clearance(kRobot, {{1, -0.28, 0.05}}, -1, false, kOpen);
  EXPECT_EQ(t.move, ClearMove::Forward);
  EXPECT_EQ(t.object_id, 1);
  EXPECT_NEAR(t.distance, exit_fwd(-0.28, 0.05), 1e-6);   // 0.076 m: then 0.33 m behind
}

TEST(TurnClearance, object_beside_prefers_forward)
{
  const auto t = turn_clearance(kRobot, {{1, 0.0, 0.25}}, -1, false, kOpen);
  EXPECT_EQ(t.move, ClearMove::Forward);
  EXPECT_NEAR(t.distance, exit_fwd(0.0, 0.25), 1e-6);
}

// docs/sm-scenario-random.md finding 4 (seed 4): the carton 0.25 m straight ahead at the first viewpoint, swept by
// the rear corner when the robot turned left to drive on. Empty-handed: back up the way it came.
TEST(TurnClearance, object_ahead_backs_up_the_way_it_came)
{
  const auto t = turn_clearance(kRobot, {{1, 0.248, -0.051}}, -1, false, kOpen);
  EXPECT_EQ(t.move, ClearMove::Backward);
  EXPECT_NEAR(t.distance, exit_back(0.248, -0.051), 1e-6);   // 0.108 m
}

TEST(TurnClearance, holding_with_no_room_ahead_puts_it_down_behind)
{
  const auto t = turn_clearance(kRobot, {{1, 0.248, -0.051}}, -1, true, kOpen);
  EXPECT_EQ(t.move, ClearMove::PutDown);
  // Back up b, turn, put down 0.16 m behind, back away 0.20 m: the object must stay 0.33 m off after the retreat,
  // 0.248 + b - 0.20 >= 0.326 -> b >= 0.278, in 0.02 m steps.
  EXPECT_NEAR(t.distance, 0.28, 0.011);
}

TEST(TurnClearance, holding_but_not_allowed_backs_up)
{
  const auto t = turn_clearance(kRobot, {{1, 0.248, -0.051}}, -1, false, kOpen);
  EXPECT_EQ(t.move, ClearMove::Backward);
}

TEST(TurnClearance, holding_with_room_ahead_drives_forward_and_keeps_it)
{
  const auto t = turn_clearance(kRobot, {{1, -0.28, 0.05}}, -1, true, kOpen);
  EXPECT_EQ(t.move, ClearMove::Forward);
}

TEST(TurnClearance, holding_without_room_for_the_put_down_backs_up_only)
{
  // A wall 0.15 m behind the start: enough to back out of the circle, not for the put-down and the retreat.
  const PoseFree wall_behind = [](const Pose2D & p) {return p.x > -0.15;};
  const auto t = turn_clearance(kRobot, {{1, 0.248, -0.051}}, -1, true, wall_behind);
  EXPECT_EQ(t.move, ClearMove::Backward);
  EXPECT_NEAR(t.distance, exit_back(0.248, -0.051), 1e-6);
}

TEST(TurnClearance, wall_ahead_and_object_behind_is_blocked)
{
  const PoseFree wall_ahead = [](const Pose2D & p) {return p.x < 0.01;};
  const auto t = turn_clearance(kRobot, {{1, -0.28, 0.0}}, -1, false, wall_ahead);
  EXPECT_EQ(t.move, ClearMove::Blocked);   // backing up would push the object behind
  EXPECT_EQ(t.object_id, 1);
}

TEST(TurnClearance, wall_behind_and_object_ahead_is_blocked)
{
  const PoseFree wall_behind = [](const Pose2D & p) {return p.x > -0.01;};
  const auto t = turn_clearance(kRobot, {{1, 0.25, 0.0}}, -1, false, wall_behind);
  EXPECT_EQ(t.move, ClearMove::Blocked);
}

TEST(TurnClearance, forward_must_not_bring_another_object_into_the_circle)
{
  // Object 1 behind, object 2 0.36 m ahead: forward would take 2 to 0.28 m; backward runs into 1.
  const auto t = turn_clearance(kRobot, {{1, -0.28, 0.0}, {2, 0.36, 0.0}}, -1, false, kOpen);
  EXPECT_EQ(t.move, ClearMove::Blocked);
}

TEST(TurnClearance, too_far_to_move_is_blocked)
{
  TurnClearanceParams p;
  p.max_forward = 0.05;
  p.max_backward = 0.05;
  const auto t = turn_clearance(kRobot, {{1, 0.0, 0.25}}, -1, false, kOpen, p);
  EXPECT_EQ(t.move, ClearMove::Blocked);
}

TEST(TurnClearance, target_straight_ahead_does_not_count_elsewhere_it_does)
{
  // At the pick pose the target lies 0.16 m ahead: the robot drives at it, no move.
  EXPECT_EQ(turn_clearance(kRobot, {{5, 0.16, 0.0}}, 5, false, kOpen).move, ClearMove::None);
  // Another object at that spot counts.
  EXPECT_EQ(turn_clearance(kRobot, {{5, 0.16, 0.0}}, 7, false, kOpen).move, ClearMove::Backward);
  // The target behind the robot (turning to face it would sweep it) counts.
  EXPECT_EQ(turn_clearance(kRobot, {{5, -0.28, 0.05}}, 5, false, kOpen).move, ClearMove::Forward);
}

TEST(TurnClearance, heading_is_respected)
{
  // Facing +y: the object 0.25 m ahead lies at (0, 0.25) in the map; backing up goes to -y.
  const Pose2D r{1.0, 1.0, M_PI / 2.0};
  double last_y = 10.0;
  const PoseFree track = [&last_y](const Pose2D & p) {last_y = p.y; return true;};
  const auto t = turn_clearance(r, {{1, 1.0, 1.25}}, -1, false, track);
  EXPECT_EQ(t.move, ClearMove::Backward);
  EXPECT_LT(last_y, 1.0);   // the checked poses lie behind, at -y
}

TEST(PutDownBackup, nothing_near_turns_where_it_stands)
{
  const auto b = put_down_backup(kRobot, {{1, 1.0, 0.0}}, kOpen);
  ASSERT_TRUE(b.has_value());
  EXPECT_DOUBLE_EQ(*b, 0.0);
}

TEST(PutDownBackup, swap_blocker_ahead_backs_up_first)
{
  // X1: the blocking object 0.25 m ahead. Turning on the spot would sweep it.
  const auto b = put_down_backup(kRobot, {{9, 0.25, 0.0}}, kOpen);
  ASSERT_TRUE(b.has_value());
  EXPECT_GE(0.25 + *b - 0.20, 0.33 - 1e-9);   // still outside the circle after the retreat toward it
  EXPECT_LE(*b, 0.30);
}

TEST(PutDownBackup, wall_behind_gives_nothing)
{
  const PoseFree wall_behind = [](const Pose2D & p) {return p.x > -0.05;};
  EXPECT_FALSE(put_down_backup(kRobot, {{9, 0.25, 0.0}}, wall_behind).has_value());
}

TEST(PutDownBackup, no_room_to_turn_backs_up_until_there_is)
{
  // Turning is possible only where x < -0.11 (say a box beside the start); straight along x is free.
  const PoseFree turn_free = [](const Pose2D & p) {
      return std::abs(std::remainder(p.yaw, M_PI)) < 1e-6 || p.x < -0.11;
    };
  const auto b = put_down_backup(kRobot, {}, turn_free);
  ASSERT_TRUE(b.has_value());
  EXPECT_NEAR(*b, 0.12, 1e-6);
}

// ---- approach_heading (p3_hidden: the bottle in the north-west corner) ----------------------------------------

namespace
{
// Footprint x -0.21..0.10, y +-0.158 at p off axis-aligned rectangles (x0, y0, x1, y1), sampled every 0.01 m.
PoseFree off_rects(std::vector<std::array<double, 4>> rects)
{
  return [rects](const Pose2D & p) {
           const double c = std::cos(p.yaw), s = std::sin(p.yaw);
           for (double fx = -0.21; fx <= 0.10 + 1e-9; fx += 0.01) {
             for (double fy = -0.158; fy <= 0.158 + 1e-9; fy += 0.01) {
               const double x = p.x + c * fx - s * fy, y = p.y + s * fx + c * fy;
               for (const auto & r : rects) {
                 if (x >= r[0] && x <= r[2] && y >= r[1] && y <= r[3]) {
                   return false;
                 }
               }
             }
           }
           return true;
         };
}

// p3_hidden (mission_flow_world.py): west wall, north wall, wall I2 (x 0.825 from y 1.55) and the box south of the
// corner (seed 'p3_hidden'). Only headings 119..135 deg fit from 0.16 to 0.28 m before the bottle at (0.35, 1.75).
const PoseFree kCorner = off_rects({{0.06, 0.035, 0.09, 1.965}, {0.06, 1.935, 2.34, 1.965},
    {0.81, 1.535, 0.84, 1.965}, {0.186, 1.291, 0.391, 1.361}, {0.912, 1.392, 0.982, 1.597}});
double deg(double rad) {return rad * 180.0 / M_PI;}
}  // namespace

TEST(ApproachHeading, open_floor_keeps_the_heading)
{
  const auto h = approach_heading(1.0, 1.0, 0.3, 0.16, 0.28, kOpen, M_PI / 4.0);
  ASSERT_TRUE(h.has_value());
  EXPECT_NEAR(*h, 0.3, 1e-12);
}

TEST(ApproachHeading, left_offset_checks_the_poses_it_stands_at)
{
  // Object at (1, 1), facing +x from 0.26 to 0.38 m before it. A wall up to y 0.83 under that stretch: head-on the
  // footprint (y +-0.158 around 1.0) keeps 1.2 cm off it, with the object 3.5 cm left (robot 3.5 cm to the right)
  // the footprint reaches y 0.807 and touches it, so the heading has to turn.
  const PoseFree wall = off_rects({{0.40, 0.70, 0.80, 0.83}});
  const auto head_on = approach_heading(1.0, 1.0, 0.0, 0.26, 0.38, wall, M_PI / 4.0);
  ASSERT_TRUE(head_on.has_value());
  EXPECT_NEAR(*head_on, 0.0, 1e-12);
  const double left = 0.035;
  const auto h = approach_heading(1.0, 1.0, 0.0, 0.26, 0.38, wall, M_PI / 4.0, 5.0 * M_PI / 180.0, 0.02, PoseFree(),
    left);
  ASSERT_TRUE(h.has_value());
  EXPECT_GT(std::fabs(*h), 1e-6);
  for (double d : {0.26, 0.32, 0.38}) {
    const double c = std::cos(*h), s = std::sin(*h);
    const Pose2D p{1.0 - d * c + left * s, 1.0 - d * s - left * c, *h};
    EXPECT_TRUE(wall(p)) << d;
    // the object sits at (d, left) in that base_link
    EXPECT_NEAR(c * (1.0 - p.x) + s * (1.0 - p.y), d, 1e-9);
    EXPECT_NEAR(-s * (1.0 - p.x) + c * (1.0 - p.y), left, 1e-9);
  }
}

TEST(ApproachHeading, corner_turns_to_the_nearest_heading_that_fits)
{
  // The variants that missed in p3_hidden: 114, 144 and 84 deg turn to the fan's near edge.
  for (double wanted : {114.0, 144.0, 84.0}) {
    const auto h = approach_heading(0.35, 1.75, wanted * M_PI / 180.0, 0.16, 0.28, kCorner, M_PI / 4.0);
    ASSERT_TRUE(h.has_value()) << wanted;
    EXPECT_GE(deg(*h), 118.9) << wanted;
    EXPECT_LE(deg(*h), 135.1) << wanted;
    EXPECT_TRUE(kCorner(Pose2D{0.35 - 0.28 * std::cos(*h), 1.75 - 0.28 * std::sin(*h), *h}));
  }
  // The nearest, in 5 deg steps: 114 -> 119, 144 -> 134.
  EXPECT_NEAR(deg(*approach_heading(0.35, 1.75, 114.0 * M_PI / 180.0, 0.16, 0.28, kCorner, M_PI / 4.0)), 119.0, 1e-6);
  EXPECT_NEAR(deg(*approach_heading(0.35, 1.75, 144.0 * M_PI / 180.0, 0.16, 0.28, kCorner, M_PI / 4.0)), 134.0, 1e-6);
}

TEST(ApproachHeading, nothing_within_the_turn_gives_nothing)
{
  // From the north (-90 deg) the robot would stand in the wall; the fan is 135 deg away.
  EXPECT_FALSE(approach_heading(0.35, 1.75, -M_PI / 2.0, 0.16, 0.28, kCorner, M_PI / 4.0).has_value());
  // No turn allowed: only the wanted heading.
  EXPECT_FALSE(approach_heading(0.35, 1.75, 114.0 * M_PI / 180.0, 0.16, 0.28, kCorner, 0.0).has_value());
}

TEST(ApproachHeading, turns_across_pi)
{
  // Only headings just past pi (facing west, slightly south) fit: wanted pi - 0.05 turns to -pi + 0.037.
  const PoseFree past_pi = [](const Pose2D & p) {return std::cos(p.yaw) < -0.99 && std::sin(p.yaw) < 0.0;};
  const auto h = approach_heading(1.0, 0.0, M_PI - 0.05, 0.16, 0.28, past_pi, M_PI / 4.0);
  ASSERT_TRUE(h.has_value());
  EXPECT_NEAR(*h, -M_PI - 0.05 + 5.0 * M_PI / 180.0, 1e-9);
}

// ---- turn_room_on_map: no room to turn against a wall or a box (2026-12-07, p3_random seed 5, p3_hidden) ---------

namespace
{
// Box 0.07 x 0.21 m just ahead of the robot at the origin (facing +x), as in p3_random seed 5.
const PoseFree kBoxAhead = off_rects({{0.14, -0.10, 0.21, 0.11}});
}  // namespace

TEST(TurnRoomOnMap, open_floor_needs_no_move)
{
  EXPECT_EQ(turn_room_on_map(kRobot, {}, kOpen).move, ClearMove::None);
}

TEST(TurnRoomOnMap, box_ahead_backs_up_the_way_it_came)
{
  ASSERT_FALSE(can_turn_around(kRobot, kBoxAhead));
  const auto t = turn_room_on_map(kRobot, {}, kBoxAhead);
  ASSERT_EQ(t.move, ClearMove::Backward);   // forward runs into the box
  EXPECT_GT(t.distance, 0.0);
  EXPECT_LE(t.distance, 0.50 + 1e-9);
  EXPECT_TRUE(can_turn_around(Pose2D{-t.distance, 0.0, 0.0}, kBoxAhead));
}

TEST(TurnRoomOnMap, box_behind_drives_forward_first)
{
  const PoseFree box_behind = off_rects({{-0.31, -0.10, -0.24, 0.11}});
  ASSERT_FALSE(can_turn_around(kRobot, box_behind));
  const auto t = turn_room_on_map(kRobot, {}, box_behind);
  ASSERT_EQ(t.move, ClearMove::Forward);
  EXPECT_TRUE(can_turn_around(Pose2D{t.distance, 0.0, 0.0}, box_behind));
  // The shortest move that frees the turn, then `extra` beyond it.
  EXPECT_FALSE(can_turn_around(Pose2D{t.distance - 0.03 - 0.021, 0.0, 0.0}, box_behind));
}

TEST(TurnRoomOnMap, keeps_recorded_objects_out_of_the_circle)
{
  // Backing up about 0.12 m frees the turn, but an object lies 0.40 m behind: it would end within 0.33 m of it.
  const auto t = turn_room_on_map(kRobot, {{1, -0.40, 0.0}}, kBoxAhead);
  EXPECT_NE(t.move, ClearMove::Backward);
}

// Right after placing (no retreat), p3_random seed 9107: the front is over the bin on the map, so the robot's own pose
// is not free. It backs out the way it came in, until it can turn.
TEST(TurnRoomOnMap, front_over_the_bin_backs_out_the_way_it_came)
{
  const PoseFree bin_ahead = off_rects({{0.09, -0.10, 0.29, 0.10}});
  ASSERT_FALSE(bin_ahead(kRobot));
  const auto t = turn_room_on_map(kRobot, {}, bin_ahead);
  ASSERT_EQ(t.move, ClearMove::Backward);
  EXPECT_LE(t.distance, 0.50 + 1e-9);
  EXPECT_TRUE(can_turn_around(Pose2D{-t.distance, 0.0, 0.0}, bin_ahead));
}

TEST(TurnRoomOnMap, overlap_does_not_let_it_back_through_a_wall)
{
  // Overlapping ahead, and a wall 0.30 m behind: once free, backing on into the wall is still refused.
  const PoseFree both = off_rects({{0.09, -0.10, 0.29, 0.10}, {-0.36, -0.30, -0.30, 0.30}});
  EXPECT_EQ(turn_room_on_map(kRobot, {}, both).move, ClearMove::Blocked);
}

TEST(TurnRoomOnMap, boxed_in_both_ways_is_blocked)
{
  const PoseFree boxed = off_rects({{0.14, -0.10, 0.21, 0.11}, {-0.31, -0.10, -0.24, 0.11}});
  EXPECT_EQ(turn_room_on_map(kRobot, {}, boxed).move, ClearMove::Blocked);
}

// Straight approach (z11): robot in a pocket, object 0.50 m ahead and to the left; goal 0.16 m before it facing it,
// pre-goal 0.12 m before that.
namespace
{
const Pose2D kGoal{0.30, 0.20, 0.0};   // object at (0.46, 0.20)
}  // namespace

TEST(StraightApproach, open_floor_gives_turn_line_turn_line)
{
  const auto p = straight_approach(kRobot, kGoal, 0.12, {{7, 0.46, 0.20}}, 7, kOpen);
  ASSERT_TRUE(p.has_value());
  ASSERT_GE(p->size(), 3u);
  EXPECT_NEAR(p->front().x, 0.0, 1e-9);
  EXPECT_NEAR(p->front().yaw, std::atan2(0.20, 0.18), 1e-9);   // toward the pre-goal (0.18, 0.20)
  EXPECT_NEAR(p->back().x, 0.30, 1e-9);
  EXPECT_NEAR(p->back().y, 0.20, 1e-9);
  EXPECT_NEAR(p->back().yaw, 0.0, 1e-9);
}

TEST(StraightApproach, wall_across_the_line_refuses)
{
  const PoseFree wall = off_rects({{0.10, 0.25, 0.20, 0.35}});   // under the front-left corner near the pre-goal
  ASSERT_TRUE(wall(kRobot));
  EXPECT_FALSE(straight_approach(kRobot, kGoal, 0.12, {}, -1, wall).has_value());
}

TEST(StraightApproach, other_object_on_the_line_refuses_target_does_not)
{
  EXPECT_FALSE(straight_approach(kRobot, kGoal, 0.12, {{3, 0.18, 0.30}}, 7, kOpen).has_value());
  EXPECT_TRUE(straight_approach(kRobot, kGoal, 0.12, {{3, 0.18, 0.30}}, 3, kOpen).has_value());
}

TEST(StraightApproach, too_long_refuses)
{
  EXPECT_FALSE(straight_approach(kRobot, Pose2D{1.2, 0.0, 0.0}, 0.12, {}, -1, kOpen, TurnClearanceParams(), 0.8)
    .has_value());
}

// Approach heading keeps off the other recorded objects (2026-12-07): target at (0.5, 0), approached facing +x
// from reach 0.16 to 0.28; another object at (0.30, 0.12) lies under that footprint.
TEST(ApproachHeading, turns_away_from_another_recorded_object)
{
  const std::vector<ClearanceObject> objects{{1, 0.5, 0.0}, {2, 0.30, 0.12}};
  const double turn = 45.0 * M_PI / 180.0;
  EXPECT_NEAR(*approach_heading(0.5, 0.0, 0.0, 0.16, 0.28, kOpen, turn), 0.0, 1e-9);  // map only: straight
  const auto free = free_of_objects(kOpen, objects, 1);
  const auto h = approach_heading(0.5, 0.0, 0.0, 0.16, 0.28, free, turn);
  ASSERT_TRUE(h.has_value());
  EXPECT_GT(std::abs(*h), 1e-6);
  for (double d = 0.16; d <= 0.28 + 1e-9; d += 0.02) {
    EXPECT_FALSE(footprint_touches(Pose2D{0.5 - d * std::cos(*h), -d * std::sin(*h), *h}, objects[1]));
  }
  // the target itself never counts
  EXPECT_NEAR(*approach_heading(0.5, 0.0, 0.0, 0.16, 0.28, free_of_objects(kOpen, {{1, 0.5, 0.0}}, 1), turn),
    0.0, 1e-9);
}

// Room to turn at the approach pose (real maze 2026-12-10: an approach beside a box, the next start turn pushed it).
// A box runs along the robot's right at the straight approach (heading 0): the footprint fits, a turn there sweeps the
// box. With the room check the heading turns until the approach pose can turn half a turn; without it stays 0.
TEST(ApproachHeading, prefers_a_pose_with_room_to_turn)
{
  const PoseFree box_right = off_rects({{0.60, 0.70, 0.95, 0.82}});   // 12 cm deep, 2 cm off the footprint
  const PoseFree room = [box_right](const Pose2D & p) {return can_turn_around(p, box_right);};
  const double turn = 45.0 * M_PI / 180.0;
  ASSERT_TRUE(box_right(Pose2D{0.84, 1.0, 0.0}));
  ASSERT_FALSE(room(Pose2D{0.84, 1.0, 0.0}));
  EXPECT_NEAR(*approach_heading(1.0, 1.0, 0.0, 0.16, 0.28, box_right, turn), 0.0, 1e-9);
  const auto h = approach_heading(1.0, 1.0, 0.0, 0.16, 0.28, box_right, turn, 5.0 * M_PI / 180.0, 0.02, room);
  ASSERT_TRUE(h.has_value());
  // The nearest heading whose pose can turn: from the left of the object, the pose moves away from the box (-5 deg
  // lifts it 1.4 cm, enough without a margin for the clockwise half-turn: the front corners reach 0.187 m)
  EXPECT_NEAR(deg(*h), -5.0, 1e-6);
  EXPECT_TRUE(room(Pose2D{1.0 - 0.16 * std::cos(*h), 1.0 - 0.16 * std::sin(*h), *h}));
  // No heading within the turn has room: nothing (goal_for then takes the first that fits, as before)
  const PoseFree never = [](const Pose2D &) {return false;};
  EXPECT_FALSE(approach_heading(1.0, 1.0, 0.0, 0.16, 0.28, box_right, turn, 5.0 * M_PI / 180.0, 0.02, never)
    .has_value());
}

// Room to turn at a goal (2026-12-07): the goal moves along its heading, forward first.
TEST(GoalRoomToTurn, nothing_within_keeps_the_goal)
{
  const auto g = goal_room_to_turn(kRobot, {{1, 0.40, 0.0}}, kOpen);
  ASSERT_TRUE(g.has_value());
  EXPECT_NEAR(g->x, 0.0, 1e-9);
}

TEST(GoalRoomToTurn, object_behind_moves_the_goal_forward)
{
  const auto g = goal_room_to_turn(kRobot, {{1, -0.28, 0.05}}, kOpen);
  ASSERT_TRUE(g.has_value());
  EXPECT_NEAR(g->x, exit_fwd(-0.28, 0.05), 1e-6);
  EXPECT_NEAR(g->y, 0.0, 1e-9);
  EXPECT_NEAR(g->yaw, 0.0, 1e-9);
}

TEST(GoalRoomToTurn, backward_only_for_bin_fronts)
{
  TurnClearanceParams p;
  p.max_forward = 0.0;
  const auto g = goal_room_to_turn(kRobot, {{1, 0.28, 0.0}}, kOpen, p);   // object ahead: back off
  ASSERT_TRUE(g.has_value());
  EXPECT_NEAR(g->x, -exit_back(0.28, 0.0), 1e-6);
  EXPECT_FALSE(goal_room_to_turn(kRobot, {{1, -0.28, 0.0}}, kOpen, p).has_value());  // behind: 0.64 m > 0.50
}

// ---- reverse_out: back out the way it came in (2026-12-09, p3_random seed 9107) --------------------------------------

namespace
{
// The can bin's pocket in arena_p3: bin front x 2.117 (y 0.377..0.623), east wall x 2.325, south wall y 0.05, wall I1
// x 1.575 from the south wall up to y 0.45. The robot placed from (2.027, 0.45) facing east.
// Map cells are coarse (0.05 m) and SLAM thickens edges: the bin and I1 are drawn 0.03 m larger, as on the
// occupancy map (straight backward is blocked there, as in the run).
const PoseFree kBinPocket = off_rects({{2.087, 0.347, 2.32, 0.653}, {2.31, 0.0, 2.34, 2.0}, {0.0, 0.035, 2.34, 0.06},
    {1.545, 0.035, 1.605, 0.45}});
const Pose2D kAtBin{2.027, 0.45, 0.0};

// Came in from the north: south down x 1.677, then a quarter turn (radius 0.35) to face east at the bin.
std::vector<Pose2D> came_from_north_west()
{
  std::vector<Pose2D> c;
  for (double y = 1.10; y > 0.80 + 1e-9; y -= 0.025) {   // straight south down x 1.677
    c.push_back(Pose2D{1.677, y, -M_PI / 2.0});
  }
  for (int i = 0; i <= 40; ++i) {   // quarter circle, centre (2.027, 0.80), radius 0.35
    const double a = M_PI + M_PI / 2.0 * i / 40.0;
    c.push_back(Pose2D{2.027 + 0.35 * std::cos(a), 0.80 + 0.35 * std::sin(a), a + M_PI / 2.0});
  }
  return c;
}
}  // namespace

TEST(ReverseOut, straight_back_cannot_turn_in_the_bin_pocket)
{
  EXPECT_EQ(turn_room_on_map(kAtBin, {}, kBinPocket).move, ClearMove::Blocked);
}

TEST(ReverseOut, backs_out_along_the_way_in_until_it_can_turn)
{
  const auto came = came_from_north_west();
  const auto out = reverse_out(kAtBin, came, {}, kBinPocket);
  ASSERT_TRUE(out.has_value());
  ASSERT_FALSE(out->empty());
  EXPECT_TRUE(can_turn_around(out->back(), kBinPocket));
  for (size_t i = 0; i + 1 < out->size(); ++i) {   // stops at the first pose where it can turn
    EXPECT_FALSE(can_turn_around((*out)[i], kBinPocket)) << "pose " << i;
  }
  bool out_of_overlap = false;   // poses over the bin only at the start, then all free
  for (const auto & q : *out) {
    out_of_overlap = out_of_overlap || kBinPocket(q);
    EXPECT_TRUE(!out_of_overlap || kBinPocket(q));
  }
  EXPECT_TRUE(out_of_overlap);
}

TEST(ReverseOut, not_at_the_end_of_the_way_in_gives_nothing)
{
  EXPECT_FALSE(reverse_out(Pose2D{1.0, 1.0, 0.0}, came_from_north_west(), {}, kBinPocket).has_value());
}

TEST(ReverseOut, recorded_object_keeps_it_backing_or_gives_nothing)
{
  const auto came = came_from_north_west();
  const auto free_out = reverse_out(kAtBin, came, {}, kBinPocket);
  ASSERT_TRUE(free_out.has_value());
  // An object right at the first turnable pose: that pose does not count, it backs farther or gives up.
  const ClearanceObject o{7, free_out->back().x, free_out->back().y + 0.10};
  const auto out = reverse_out(kAtBin, came, {o}, kBinPocket);
  if (out) {
    EXPECT_GT(out->size(), free_out->size());
  }
}
