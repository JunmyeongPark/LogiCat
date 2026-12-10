// path_tracker and arm_motion: the planning side of TrackGoal / TrackStatus and ArmGoal / ArmStatus (plan 7).
// A fake PlanningIO records what would be published and lets the test answer as control would.
#include <gtest/gtest.h>

#include <cmath>
#include <deque>
#include <memory>
#include <vector>

#include "logicat_mission/planning/obstacle_grid.hpp"
#include "logicat_mission/planning/path_tracker.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/tasks/arm_motion.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace logicat_mission;
using logicat_interfaces::msg::ArmGoal;
using logicat_interfaces::msg::ArmStatus;
using logicat_interfaces::msg::TrackGoal;
using logicat_interfaces::msg::TrackStatus;

namespace
{

class FakeIO : public PlanningIO
{
public:
  explicit FakeIO(rclcpp::Clock::SharedPtr clock)
  : t_(0, 0, clock->get_clock_type()) {}
  rclcpp::Time now() const override {return t_;}
  uint64_t after(double, std::function<void()>) override {return 1;}
  void cancel_after(uint64_t) override {}
  void send_track(const TrackGoal & g) override {track.push_back(g);}
  void send_arm(const ArmGoal & g) override {arm.push_back(g);}
  uint64_t detect(const Detect::Goal &, DetectDone, ErrorFn) override {return 1;}
  void cancel_detect(uint64_t) override {}
  void advance(double s) {t_ = t_ + rclcpp::Duration::from_seconds(s);}

  std::vector<TrackGoal> track;
  std::vector<ArmGoal> arm;
  rclcpp::Time t_;
};

class Window : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  void make(const std::vector<rclcpp::Parameter> & overrides = {})
  {
    rclcpp::NodeOptions opt;
    opt.parameter_overrides(overrides);
    node = std::make_shared<rclcpp::Node>("test_window", opt);
    io = std::make_unique<FakeIO>(node->get_clock());
    io->advance(100.0);
    robot = std::make_unique<RobotState>(*node);
    tracker = std::make_unique<PathTracker>(*node, [this](const Event & e) {events.push_back(e);}, *robot, grid, *io);
    arm = std::make_unique<ArmMotion>(*node, *robot, *io);
  }

  void set_pose(double x, double y, double yaw)
  {
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "map";
    t.child_frame_id = "base_link";
    t.header.stamp = node->now();
    t.transform.translation.x = x;
    t.transform.translation.y = y;
    t.transform.rotation = quaternion_from_yaw(yaw);
    robot->tf_buffer()->setTransform(t, "test", true);
  }

  static nav_msgs::msg::Path line(double x0, double x1, double y)
  {
    nav_msgs::msg::Path p;
    p.header.frame_id = "map";
    for (double x = x0; x <= x1 + 1e-9; x += 0.05) {
      geometry_msgs::msg::PoseStamped s;
      s.pose.position.x = x;
      s.pose.position.y = y;
      s.pose.orientation.w = 1.0;
      p.poses.push_back(s);
    }
    return p;
  }

  TrackStatus status(uint8_t state, uint8_t mode = TrackStatus::MODE_NORMAL, uint16_t code = 0,
    bool commanding = true) const
  {
    TrackStatus s;
    s.id = io->track.back().id;
    s.state = state;
    s.mode = mode;
    s.error_code = code;
    s.commanding = commanding;
    return s;
  }

  std::shared_ptr<rclcpp::Node> node;
  std::unique_ptr<FakeIO> io;
  std::unique_ptr<RobotState> robot;
  ObstacleGrid grid;
  std::unique_ptr<PathTracker> tracker;
  std::unique_ptr<ArmMotion> arm;
  std::vector<Event> events;
};

}  // namespace

TEST_F(Window, FollowWithApproachArrives)
{
  make();
  tracker->start(7, line(0.0, 1.0, 0.0), 1.0, true);
  ASSERT_EQ(io->track.size(), 1u);
  const auto & g = io->track.back();
  EXPECT_EQ(g.mode, TrackGoal::NORMAL);
  EXPECT_FLOAT_EQ(g.approach_distance, 0.30f);
  EXPECT_TRUE(g.precise_end);
  EXPECT_EQ(g.path.poses.size(), 21u);
  tracker->on_status(status(TrackStatus::RUNNING, TrackStatus::MODE_APPROACH));
  EXPECT_EQ(tracker->mode(), MissionState::MODE_APPROACH);
  EXPECT_TRUE(events.empty());
  tracker->on_status(status(TrackStatus::SUCCEEDED));
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, EventType::TrackResult);
  EXPECT_EQ(events[0].track, TrackOutcome::Arrived);
  EXPECT_EQ(events[0].request_id, 7u);
}

TEST_F(Window, ViewpointWithoutApproach)
{
  make();
  tracker->start(1, line(0.0, 1.0, 0.0), 1.0, false);
  EXPECT_FLOAT_EQ(io->track.back().approach_distance, 0.0f);
  EXPECT_FALSE(io->track.back().precise_end);
}

TEST_F(Window, FailureCodeAndForeignCancel)
{
  make();
  tracker->start(1, line(0.0, 1.0, 0.0), 1.0, false);
  tracker->on_status(status(TrackStatus::FAILED, TrackStatus::MODE_NORMAL, TrackStatus::ERROR_OFF_PATH));
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, EventType::TrackResult);
  EXPECT_EQ(events[0].track, TrackOutcome::Nav2Failed);
  EXPECT_EQ(events[0].nav2_error, TrackStatus::ERROR_OFF_PATH);

  tracker->start(2, line(0.0, 1.0, 0.0), 1.0, false);
  tracker->on_status(status(TrackStatus::CANCELED));   // e-stop: we did not stop it
  ASSERT_EQ(events.size(), 2u);
  EXPECT_EQ(events[1].type, EventType::Error);
}

TEST_F(Window, ReplacedAndStoppedGoalsAreIgnored)
{
  make();
  tracker->start(1, line(0.0, 1.0, 0.0), 1.0, false);
  const auto first = io->track.back().id;
  tracker->start(2, line(0.0, 2.0, 0.0), 2.0, false);
  TrackStatus old;
  old.id = first;
  old.state = TrackStatus::CANCELED;
  tracker->on_status(old);                      // the replaced goal ends CANCELED: no event
  EXPECT_TRUE(events.empty());
  tracker->cancel();
  ASSERT_EQ(io->track.back().mode, TrackGoal::STOP);
  old.id = io->track[1].id;
  tracker->on_status(old);
  EXPECT_TRUE(events.empty());
  tracker->cancel();                             // nothing running: no second STOP
  EXPECT_EQ(io->track.size(), 3u);
}

TEST_F(Window, RetreatIsAStraightMoveBack)
{
  make();
  tracker->start_retreat(3);
  EXPECT_EQ(io->track.back().mode, TrackGoal::STRAIGHT);
  EXPECT_FLOAT_EQ(io->track.back().distance, -0.20f);
  EXPECT_EQ(tracker->mode(), MissionState::MODE_RETREAT);
  tracker->on_status(status(TrackStatus::FAILED));
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].track, TrackOutcome::BackupFailed);
}

TEST_F(Window, MotionsReportThroughTheirCallbacks)
{
  make();
  int calls = 0;
  bool ok = false;
  tracker->drive_straight(0.15, [&](bool o, const std::string &) {++calls; ok = o;});
  EXPECT_FLOAT_EQ(io->track.back().distance, 0.15f);
  tracker->on_status(status(TrackStatus::SUCCEEDED));
  EXPECT_EQ(calls, 1);
  EXPECT_TRUE(ok);
  EXPECT_TRUE(events.empty());

  tracker->follow_reverse(line(0.0, 0.5, 0.0), [&](bool o, const std::string &) {++calls; ok = o;});
  EXPECT_EQ(io->track.back().mode, TrackGoal::REVERSE);
  EXPECT_TRUE(io->track.back().precise_end);
  tracker->on_status(status(TrackStatus::FAILED, TrackStatus::MODE_REVERSE, TrackStatus::ERROR_OFF_PATH));
  EXPECT_EQ(calls, 2);
  EXPECT_FALSE(ok);
}

TEST_F(Window, UnstickTriesTheOtherSide)
{
  make();
  bool done = false;
  tracker->unstick([&]() {done = true;});
  ASSERT_EQ(io->track.back().mode, TrackGoal::SPIN);
  const float a = io->track.back().angle;
  EXPECT_NEAR(std::fabs(a), 0.6, 1e-6);
  tracker->on_status(status(TrackStatus::FAILED, TrackStatus::MODE_SPIN));
  EXPECT_FALSE(done);
  EXPECT_FLOAT_EQ(io->track.back().angle, -a);
  tracker->on_status(status(TrackStatus::SUCCEEDED, TrackStatus::MODE_SPIN));
  EXPECT_TRUE(done);

  bool turned = false;
  tracker->turn_around([&](bool o, const std::string &) {turned = o;});
  EXPECT_NEAR(io->track.back().angle, M_PI, 1e-6);
  tracker->on_status(status(TrackStatus::FAILED, TrackStatus::MODE_SPIN));
  EXPECT_NEAR(io->track.back().angle, -M_PI, 1e-6);
  tracker->on_status(status(TrackStatus::SUCCEEDED, TrackStatus::MODE_SPIN));
  EXPECT_TRUE(turned);
}

TEST_F(Window, StuckWhenCommandingButCmdVelStaysZero)
{
  make({rclcpp::Parameter("path_tracker.recheck.period", 0.0)});
  tracker->start(1, line(0.0, 1.0, 0.0), 1.0, false);
  for (int i = 0; i < 30; ++i) {   // 3 s at 10 Hz: control commands, collision_monitor holds /cmd_vel at zero
    tracker->on_status(status(TrackStatus::RUNNING));
    tracker->on_cmd_vel(0.0, 0.0, io->now());
    tracker->tick();
    io->advance(0.1);
  }
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, EventType::TrackStuck);
}

TEST_F(Window, NotStuckWhileTheWheelsGetCommands)
{
  make({rclcpp::Parameter("path_tracker.recheck.period", 0.0)});
  tracker->start(1, line(0.0, 1.0, 0.0), 1.0, false);
  for (int i = 0; i < 30; ++i) {
    tracker->on_status(status(TrackStatus::RUNNING));
    tracker->on_cmd_vel(0.1, 0.0, io->now());
    tracker->tick();
    io->advance(0.1);
  }
  EXPECT_TRUE(events.empty());
}

TEST_F(Window, RecheckStopsWhenTheGridBlocksThePath)
{
  make();
  nav_msgs::msg::OccupancyGrid m;
  m.info.resolution = 0.03f;
  m.info.width = 100;
  m.info.height = 100;
  m.info.origin.position.x = -1.0;
  m.info.origin.position.y = -1.5;
  m.data.assign(100 * 100, 0);
  grid.set_map(m);
  grid.update();
  set_pose(0.0, 0.0, 0.0);
  tracker->start(1, line(0.0, 1.0, 0.0), 1.0, false);
  tracker->on_status(status(TrackStatus::RUNNING));
  for (int i = 0; i < 3; ++i) {
    io->advance(0.6);
    tracker->tick();
  }
  EXPECT_TRUE(events.empty());
  grid.set_objects({{0.7, 0.0}});   // a box appears on the path
  grid.update();
  io->advance(0.6);
  tracker->tick();                  // 1st blocked answer
  EXPECT_TRUE(events.empty());
  io->advance(0.6);
  tracker->tick();                  // 2nd: confirmed
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].track, TrackOutcome::PathBlocked);
  EXPECT_EQ(io->track.back().mode, TrackGoal::STOP);
}

TEST_F(Window, ResponseTimeoutOnlyWhenSet)
{
  make();
  tracker->start(1, line(0.0, 1.0, 0.0), 1.0, false);
  io->advance(30.0);
  tracker->tick();
  EXPECT_TRUE(events.empty());      // default 0 = no timeout

  make({rclcpp::Parameter("path_tracker.response_timeout", 2.0)});
  tracker->start(1, line(0.0, 1.0, 0.0), 1.0, false);
  io->advance(3.0);
  tracker->tick();
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].type, EventType::Error);
}

TEST_F(Window, ArmPoseAndPick)
{
  make();
  bool ok = false;
  std::string why;
  arm->observe(0.5, [&](bool o, const std::string & w) {ok = o; why = w;});
  ASSERT_EQ(io->arm.size(), 1u);
  EXPECT_EQ(io->arm[0].mode, ArmGoal::POSE);
  EXPECT_EQ(io->arm[0].pose_name, "observe");
  EXPECT_FLOAT_EQ(io->arm[0].joint1, 0.5f);
  ArmStatus s;
  s.id = io->arm[0].id + 99;
  s.state = ArmStatus::SUCCEEDED;
  arm->on_status(s);               // someone else's id: ignored
  EXPECT_FALSE(ok);
  s.id = io->arm[0].id;
  s.state = ArmStatus::RUNNING;
  arm->on_status(s);
  EXPECT_FALSE(ok);
  s.state = ArmStatus::SUCCEEDED;
  arm->on_status(s);
  EXPECT_TRUE(ok);

  arm->to_pose("drive", [&](bool o, const std::string & w) {ok = o; why = w;});
  EXPECT_TRUE(std::isnan(io->arm.back().joint1));
  s.id = io->arm.back().id;
  s.state = ArmStatus::FAILED;
  s.fault.code = "F90";
  arm->on_status(s);
  EXPECT_FALSE(ok);
  EXPECT_NE(why.find("F90"), std::string::npos);

  ArmStatus got;
  ArmGoal g;
  g.object_class = "can";
  g.target.point.x = 0.16;
  arm->pick(g, [&](const ArmStatus & r) {got = r;});
  EXPECT_EQ(io->arm.back().mode, ArmGoal::PICK);
  EXPECT_EQ(io->arm.back().object_class, "can");
  s.id = io->arm.back().id;
  s.state = ArmStatus::FAILED;
  s.fault.code = "F21";
  arm->on_status(s);
  EXPECT_EQ(got.fault.code, "F21");

  arm->place(g, [&](const ArmStatus &) {});
  arm->cancel();
  EXPECT_EQ(io->arm.back().mode, ArmGoal::STOP);
  const size_t n = io->arm.size();
  arm->cancel();                    // nothing running: no second STOP
  EXPECT_EQ(io->arm.size(), n);
}

TEST_F(Window, RecheckLeavesOutTheApproachPart)
{
  make();
  nav_msgs::msg::OccupancyGrid m;
  m.info.resolution = 0.03f;
  m.info.width = 100;
  m.info.height = 100;
  m.info.origin.position.x = -1.0;
  m.info.origin.position.y = -1.5;
  m.data.assign(100 * 100, 0);
  grid.set_map(m);
  grid.set_objects({{1.15, 0.0}});   // something right after the path end (a bin face): its padding covers the end
  grid.update();
  set_pose(0.0, 0.0, 0.0);
  tracker->start(1, line(0.0, 1.0, 0.0), 1.0, true);
  tracker->on_status(status(TrackStatus::RUNNING));
  for (int i = 0; i < 4; ++i) {
    io->advance(0.6);
    tracker->tick();
  }
  EXPECT_TRUE(events.empty());       // the last 0.30 m (APPROACH) is not re-checked
}
