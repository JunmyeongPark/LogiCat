// TargetPlanner bin fronts (user 2026-12-12): every bin shows its own tag - no material by elimination when
// infer_last_bin is false - and each look at a bin front stands somewhere else (bin_view_angles, bin_view_step).
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/planning/robot_state.hpp"

using namespace logicat_mission;

namespace
{

class Bins : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void make(bool infer, std::vector<int64_t> read = {0, 1, 2}, std::vector<double> side = {}, bool aim = false, bool wall = false)
  {
    rclcpp::NodeOptions o;
    o.parameter_overrides({
        {"target_planner.bin_poses", std::vector<double>{0.25, 1.75, 90.0, 0.75, 1.75, 90.0, 1.25, 1.75, 90.0}},
        {"target_planner.bin_tag_ids", std::vector<int64_t>{30, 31, 32}},
        {"target_planner.bin_tag_classes", std::vector<std::string>{"can", "plastic", "paper"}},
        {"target_planner.bin_read", read},
        {"target_planner.infer_last_bin", infer},
        {"target_planner.bin_check_distance", 0.30},
        {"target_planner.bin_view_angles", std::vector<double>{0.0, 25.0, -25.0}},
        {"target_planner.bin_view_step", 0.15},
        {"target_planner.lying_along_axis", true},
        {"target_planner.lying_axis_offsets_deg", std::vector<double>{-15.0, -10.0, -5.0, 0.0, 5.0, 10.0, 15.0}},
        {"target_planner.reach_x", 0.16},
        {"target_planner.bin_side_stops", side},
        {"target_planner.aim_arm_at_bins", aim},
        {"target_planner.bins_on_wall", wall},
      });
    node = std::make_shared<rclcpp::Node>("test_bins", o);
    robot = std::make_unique<RobotState>(*node);
    tp = std::make_unique<TargetPlanner>(*node, *robot);
  }
  // tags 30 and 31 read at bins 2 and 1 (bin 0 left)
  void read_two()
  {
    tp->confirm_bin_tag(30, Pose2D{1.25, 1.75, 0.0});
    tp->confirm_bin_tag(31, Pose2D{0.75, 1.75, 0.0});
  }

  std::shared_ptr<rclcpp::Node> node;
  std::unique_ptr<RobotState> robot;
  std::unique_ptr<TargetPlanner> tp;
};

}  // namespace

TEST_F(Bins, NoInferenceWhenInferLastBinIsOff)
{
  make(false);
  read_two();
  EXPECT_FALSE(tp->bins_confirmed());
  EXPECT_FALSE(tp->infer_missing_bin());   // S18 no more: bin 0 has to show its tag
  EXPECT_FALSE(tp->bins_confirmed());
  EXPECT_EQ(tp->bin_check_task().target_id, kBinCheck + 0);
}

TEST_F(Bins, InferenceStillThereWhenOn)
{
  make(true);
  read_two();
  EXPECT_TRUE(tp->bins_confirmed());       // the third one at once (infer_last_bin)
}

TEST_F(Bins, EachLookStandsSomewhereElse)
{
  make(false);
  read_two();
  const double bx = 0.25, by = 1.75;
  const auto check = [&](double deg, double dist) {
      const Task t = tp->bin_check_task();
      ASSERT_EQ(t.target_id, kBinCheck + 0);
      const double yaw = (90.0 + deg) * M_PI / 180.0;
      EXPECT_NEAR(t.goal.x, bx - dist * std::cos(yaw), 1e-6) << deg << " deg " << dist << " m";
      EXPECT_NEAR(t.goal.y, by - dist * std::sin(yaw), 1e-6) << deg << " deg " << dist << " m";
      EXPECT_NEAR(std::remainder(t.goal.yaw - yaw, 2 * M_PI), 0.0, 1e-6);   // looking at the bin centre
      tp->mark_bin_checked(0);   // tag not read there
    };
  check(0.0, 0.30);
  check(25.0, 0.30);
  check(-25.0, 0.30);
  check(0.0, 0.45);
  check(25.0, 0.45);
}

// pa10 bin 2 in its pocket (user 2026-12-13): every look from the fixed side stop, the arm turned to the bin.
TEST_F(Bins, SideStopIsTheFixedGoalAndTheArmTurnsToTheBin)
{
  make(false, {0, 1, 2}, {2.0, 1.22, 1.25, 0.0});
  tp->confirm_bin_tag(30, Pose2D{0.25, 1.75, 0.0});
  tp->confirm_bin_tag(31, Pose2D{0.75, 1.75, 0.0});
  for (int look = 0; look < 4; ++look) {
    const Task t = tp->bin_check_task();
    ASSERT_EQ(t.target_id, kBinCheck + 2);
    if (look % 2 == 0) {   // side stop
      EXPECT_NEAR(t.goal.x, 1.22, 1e-9);
      EXPECT_NEAR(t.goal.y, 1.25, 1e-9);
      EXPECT_NEAR(t.goal.yaw, 0.0, 1e-9);
    } else {               // the lane may be blocked: the usual front spots (0 deg, then +25 deg)
      const double yaw = (90.0 + (look == 1 ? 0.0 : 25.0)) * M_PI / 180.0;
      EXPECT_NEAR(t.goal.x, 1.25 - 0.30 * std::cos(yaw), 1e-6) << look;
      EXPECT_NEAR(t.goal.y, 1.75 - 0.30 * std::sin(yaw), 1e-6) << look;
    }
    tp->mark_bin_checked(2);
  }
  const auto a = tp->bin_look_joint1(2, Pose2D{1.22, 1.25, 0.0});
  ASSERT_TRUE(a.has_value());
  EXPECT_NEAR(*a, std::atan2(1.75 - 1.25, 1.25 - (1.22 - 0.08)), 1e-6);   // from the joint1 axis, ~78 deg left
  const auto far_left = tp->bin_look_joint1(2, Pose2D{1.40, 1.25, 0.0});
  ASSERT_TRUE(far_left.has_value());
  EXPECT_NEAR(*far_left, 1.50, 1e-9);   // clamped below control's joint1 limit
  EXPECT_FALSE(tp->bin_look_joint1(1, Pose2D{0.75, 1.45, M_PI / 2}).has_value());   // no side stop: facing it
  EXPECT_TRUE(tp->near_side_stop(Pose2D{1.0, 1.25, 0.0}, 0.45));
  EXPECT_FALSE(tp->near_side_stop(Pose2D{0.6, 1.25, 0.0}, 0.45));
  EXPECT_FALSE(tp->near_side_stop(Pose2D{1.25, 1.30, M_PI / 2}, 0.45));   // its front spot, facing the bin: not the lane
  EXPECT_FALSE(tp->near_side_stop(Pose2D{1.0, 1.45, 0.0}, 0.45));         // off the lane line
  // aim_arm_at_bins: every bin, from wherever the robot stands
  tp.reset();
  robot.reset();
  node.reset();
  make(false, {0, 1, 2}, {}, true);
  const auto b = tp->bin_look_joint1(1, Pose2D{0.95, 1.35, M_PI / 2});   // stopped right of bin 1, facing +y
  ASSERT_TRUE(b.has_value());
  EXPECT_NEAR(*b, std::atan2(1.75 - (1.35 - 0.08), 0.75 - 0.95) - M_PI / 2, 1e-6);   // turned left toward it
}

// user 2026-12-13: bins stand flush against the wall, facing it: a tag moves its bin along the wall only
TEST_F(Bins, BinsOnWallMoveAlongTheWallOnly)
{
  make(false, {0, 1, 2}, {}, false, true);
  tp->confirm_bin_tag(32, Pose2D{1.16, 1.68, 0.0});   // 7 cm in front of the wall line y 1.75 (tag noise)
  const auto & b = tp->all_bins()[2];
  EXPECT_NEAR(b.pose.pose.position.x, 1.16, 1e-6);   // along the wall: from the tag
  EXPECT_NEAR(b.pose.pose.position.y, 1.75, 1e-6);   // off the wall: kept
}

// mission.yaml's bin_read [1, 2] (bin 0 inferred) with infer_last_bin false could only end in F30: every bin is read.
TEST_F(Bins, InferOffReadsEveryBinWhateverBinRead)
{
  make(false, {1, 2});
  read_two();
  EXPECT_FALSE(tp->bins_confirmed());
  EXPECT_EQ(tp->bin_check_task().target_id, kBinCheck + 0);
}

// Lying object along its long axis (user 2026-12-12): -15..15 deg every 5 around the axis, nearest the axis first.
TEST_F(Bins, LyingObjectGivesSevenAxisCandidates)
{
  make(false);
  Sighting l;
  l.object_class = "bottle";
  l.posture = FloorObject::POSTURE_LYING;
  l.x = 1.0;
  l.y = 0.8;
  l.yaw = 0.0;            // long axis along x
  l.confidence = 0.9;
  Task t;
  t.kind = TaskKind::Object;
  t.target_id = tp->add_sighting(l);
  const auto c = tp->goal_candidates(t);
  ASSERT_EQ(c.size(), 7u);
  const double axis = c[0].yaw;
  EXPECT_NEAR(std::remainder(axis, M_PI), 0.0, 1e-9);   // along the axis (one of its two ends)
  const double want[7] = {0, -5, 5, -10, 10, -15, 15};
  for (size_t i = 0; i < c.size(); ++i) {
    EXPECT_NEAR(std::remainder(c[i].yaw - axis, 2 * M_PI) * 180 / M_PI, want[i], 1e-6) << i;
    EXPECT_NEAR(std::hypot(c[i].x - 1.0, c[i].y - 0.8), 0.16, 1e-9) << i;              // reach_x from the object
    EXPECT_NEAR(std::remainder(std::atan2(0.8 - c[i].y, 1.0 - c[i].x) - c[i].yaw, 2 * M_PI), 0.0, 1e-9) << i;
  }
  Sighting st = l;
  st.posture = FloorObject::POSTURE_STANDING;
  st.object_class = "can";
  st.x = 0.5;
  t.target_id = tp->add_sighting(st);
  EXPECT_EQ(tp->goal_candidates(t).size(), 1u);   // standing: the one goal
}
