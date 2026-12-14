// TargetPlanner::check_unseen: a recorded object that must show up in a camera view and does not, several views in a
// row, is removed (user 2026-12-12: obstacles not seen any more are forgotten, the camera ones too).
#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/planning/robot_state.hpp"

using namespace logicat_mission;

namespace
{

// Camera at the origin looking along +x: the view is 0.1..0.6 m ahead, |y| < 0.3.
class FakeView : public FrontierSource
{
public:
  bool on{true};
  std::optional<Pose2D> next_frontier(const Pose2D &) const override {return std::nullopt;}
  void skip(const Pose2D &, FrontierSkip) override {}
  bool visible_now(double px, double py, double margin, double max_range, double & cx, double & cy) const override
  {
    cx = 0.0;
    cy = 0.0;
    return on && px > 0.1 + margin && px < 0.6 - margin && std::abs(py) < 0.3 - margin && std::hypot(px, py) <= max_range;
  }
};

class Unseen : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    node = std::make_shared<rclcpp::Node>("test_unseen");
    robot = std::make_unique<RobotState>(*node);
    tp = std::make_unique<TargetPlanner>(*node, *robot);
    tp->set_frontier_source(&view);
  }
  int32_t add(const char * cls, double x, double y)
  {
    Sighting s;
    s.object_class = cls;
    s.x = x;
    s.y = y;
    s.confidence = 0.9;
    return tp->add_sighting(s);
  }
  size_t count() const {return tp->all_objects().size();}

  std::shared_ptr<rclcpp::Node> node;
  std::unique_ptr<RobotState> robot;
  std::unique_ptr<TargetPlanner> tp;
  FakeView view;
};

}  // namespace

TEST_F(Unseen, removed_after_three_empty_views_over_a_second)
{
  const int32_t id = add("can", 0.35, 0.0);
  EXPECT_TRUE(tp->check_unseen({}, 10.0).empty());
  EXPECT_TRUE(tp->check_unseen({}, 10.5).empty());
  const auto r = tp->check_unseen({}, 11.0);
  ASSERT_EQ(r.size(), 1u);
  EXPECT_EQ(r[0], id);
  EXPECT_EQ(count(), 0u);
}

TEST_F(Unseen, three_quick_views_wait_for_the_time)
{
  add("can", 0.35, 0.0);
  tp->check_unseen({}, 10.0);
  tp->check_unseen({}, 10.1);
  EXPECT_TRUE(tp->check_unseen({}, 10.2).empty());   // 3 misses but only 0.2 s
  EXPECT_EQ(tp->check_unseen({}, 11.0).size(), 1u);
}

TEST_F(Unseen, a_detection_nearby_resets_the_count)
{
  add("can", 0.35, 0.0);
  tp->check_unseen({}, 10.0);
  tp->check_unseen({}, 10.5);
  EXPECT_TRUE(tp->check_unseen({{0.40, 0.05}}, 11.0).empty());   // seen (any class) within unseen_match
  EXPECT_TRUE(tp->check_unseen({}, 11.5).empty());
  EXPECT_TRUE(tp->check_unseen({}, 12.0).empty());
  EXPECT_EQ(tp->check_unseen({}, 12.5).size(), 1u);   // three new misses over 1.0 s
}

TEST_F(Unseen, out_of_view_is_kept)
{
  add("can", 1.0, 0.0);      // beyond the view
  add("bottle", 0.35, 0.5);  // beside it
  view.on = false;
  for (double t = 10.0; t < 15.0; t += 0.5) {
    tp->check_unseen({}, t);
  }
  EXPECT_EQ(count(), 2u);
}

TEST_F(Unseen, the_approached_object_is_kept)
{
  const int32_t id = add("can", 0.35, 0.0);
  tp->set_active_object(id);
  for (double t = 10.0; t < 15.0; t += 0.5) {
    tp->check_unseen({}, t);
  }
  EXPECT_EQ(count(), 1u);
}

TEST_F(Unseen, an_object_in_front_may_hide_it)
{
  add("can", 0.50, 0.0);
  add("bottle", 0.25, 0.01);   // on the line of sight, nearer: seen this time
  for (double t = 10.0; t < 15.0; t += 0.5) {
    tp->check_unseen({{0.25, 0.01}}, t);
  }
  EXPECT_EQ(count(), 2u);
}
