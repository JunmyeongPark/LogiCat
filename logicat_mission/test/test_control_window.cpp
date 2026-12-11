// path_tracker and arm_motion: the planning side of TrackGoal / TrackStatus and ArmGoal / ArmStatus (plan 7).
// A fake PlanningIO records what would be published and lets the test answer as control would.
#include <gtest/gtest.h>

#include <cmath>
#include <deque>
#include <memory>
#include <vector>

#include "logicat_mission/planning/obstacle_grid.hpp"
#include "logicat_mission/planning/path_planner.hpp"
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

namespace
{
nav_msgs::msg::OccupancyGrid open_map()
{
  nav_msgs::msg::OccupancyGrid m;
  m.info.resolution = 0.03f;
  m.info.width = 100;
  m.info.height = 100;
  m.info.origin.position.x = -1.0;
  m.info.origin.position.y = -1.5;
  m.data.assign(100 * 100, 0);
  return m;
}
}  // namespace

// Real robot 2026-12-10: a 0.29 m path to an object ran all in APPROACH mode, nothing was re-checked. Now the re-check
// runs in APPROACH too, up to the straight approach at the end (unchecked_tail).
TEST_F(Window, RecheckRunsInApproachUpToTheStraightApproach)
{
  make();
  grid.set_map(open_map());
  grid.set_objects({{1.15, 0.0}});   // right after the path end: its padding covers the straight approach only
  grid.update();
  set_pose(0.0, 0.0, 0.0);
  tracker->start(1, line(0.0, 1.0, 0.0), 1.0, true, 0.0, 0.15);
  tracker->on_status(status(TrackStatus::RUNNING, TrackStatus::MODE_APPROACH));
  for (int i = 0; i < 4; ++i) {
    io->advance(0.6);
    tracker->tick();
  }
  EXPECT_TRUE(events.empty());       // the last 0.15 m is not re-checked
  grid.set_objects({{1.15, 0.0}, {0.6, 0.23}});   // its cells from y 0.18: inside the drive padding (0.19),
  grid.update();                                  // off the body (0.158): APPROACH checks the body
  ASSERT_FALSE(grid.drive_free(0.6, 0.0));
  for (int i = 0; i < 3; ++i) {
    io->advance(0.6);
    tracker->tick();
  }
  EXPECT_TRUE(events.empty());
  grid.set_objects({{1.15, 0.0}, {0.6, 0.05}});   // a box on the way in, before the tail
  grid.update();
  for (int i = 0; i < 2; ++i) {
    io->advance(0.6);
    tracker->tick();
  }
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].track, TrackOutcome::PathBlocked);
}

// The shorter start turn sweeps a wall or a box (path_planner): turn the other way round first, then follow.
TEST_F(Window, PreSpinTurnsTheOtherWayFirst)
{
  make();
  tracker->start(4, line(0.0, 1.0, 0.0), 1.0, true, -3.5);
  ASSERT_EQ(io->track.size(), 1u);
  EXPECT_EQ(io->track.back().mode, TrackGoal::SPIN);
  EXPECT_FLOAT_EQ(io->track.back().angle, -3.5f);
  tracker->on_status(status(TrackStatus::SUCCEEDED, TrackStatus::MODE_SPIN));
  ASSERT_EQ(io->track.size(), 2u);
  EXPECT_EQ(io->track.back().mode, TrackGoal::NORMAL);
  EXPECT_TRUE(io->track.back().precise_end);
  EXPECT_TRUE(events.empty());
  tracker->on_status(status(TrackStatus::SUCCEEDED));
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].track, TrackOutcome::Arrived);
  // The spin fails: plan again from where it stands (K14)
  events.clear();
  tracker->start(5, line(0.0, 1.0, 0.0), 1.0, false, 2.0);
  tracker->on_status(status(TrackStatus::FAILED, TrackStatus::MODE_SPIN));
  ASSERT_EQ(events.size(), 1u);
  EXPECT_EQ(events[0].track, TrackOutcome::PathBlocked);
  EXPECT_EQ(io->track.back().mode, TrackGoal::SPIN);   // nothing followed
}

// f4d2593: backing up is shortened to the room behind on the grid (real robot 2026-12-10).
TEST_F(Window, RetreatIsShortenedByAWallBehind)
{
  make();
  auto m = open_map();
  for (int y = 0; y < 100; ++y) {
    for (int x = 22; x < 24; ++x) {   // a wall at x -0.34 .. -0.28
      m.data[y * 100 + x] = 100;
    }
  }
  grid.set_map(m);
  grid.update();
  set_pose(0.0, 0.0, 0.0);            // back of the body at -0.21: 0.07 m to the wall
  tracker->start_retreat(3);
  EXPECT_EQ(io->track.back().mode, TrackGoal::STRAIGHT);
  EXPECT_GT(io->track.back().distance, -0.05f);   // keeps the 5 cm margin (3 cm cells)
  bool refused = false;
  tracker->drive_straight(-0.20, [&refused](bool ok, const std::string &) {refused = !ok;});
  EXPECT_TRUE(refused || io->track.back().distance > -0.05f);
}

// path_planner start turn (real robot 2026-12-10: the turn at the start of a path swept a box beside the robot).
// The robot at the origin facing +x plans to (-0.6, 0): it turns 180 deg first, the shorter way is left (remainder pi).
// A block 0.25 m away at -100 deg is swept by the rear-right corner turning left, not turning right; one at +100 deg
// the other way round.
TEST_F(Window, PlannerChecksTheStartTurn)
{
  make();
  PathPlanner planner(*node, [this](const Event & e) {events.push_back(e);}, *robot, grid);
  auto m = open_map();
  const auto block = [&m](double x, double y) {
      const int cx = static_cast<int>(std::floor((x + 1.0) / 0.03));
      const int cy = static_cast<int>(std::floor((y + 1.5) / 0.03));
      m.data[cy * 100 + cx] = 100;
    };
  block(-0.043, -0.246);
  grid.set_map(m);
  grid.update();
  set_pose(0.0, 0.0, 0.0);
  planner.start(1, Pose2D{-0.6, 0.0, M_PI}, false);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_TRUE(events[0].path_found);
  EXPECT_TRUE(events[0].footprint_ok);
  EXPECT_LT(planner.pre_spin(), -M_PI + 0.05);     // right round instead (the A* start aims at about 174 deg)
  EXPECT_GT(planner.pre_spin(), -M_PI - 0.25);
  EXPECT_FALSE(planner.start_turn_blocked());
  // Blocked both ways: refused at its start
  block(-0.043, 0.246);
  grid.set_map(m);
  grid.update();
  events.clear();
  planner.start(2, Pose2D{-0.6, 0.0, M_PI}, false);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_TRUE(events[0].path_found);
  EXPECT_FALSE(events[0].footprint_ok);
  EXPECT_TRUE(planner.start_turn_blocked());
  ASSERT_TRUE(planner.collision_along().has_value());
  EXPECT_DOUBLE_EQ(*planner.collision_along(), 0.0);
  EXPECT_DOUBLE_EQ(planner.pre_spin(), 0.0);
  // Ahead needs no turn: nothing to check
  events.clear();
  planner.start(3, Pose2D{0.6, 0.0, 0.0}, false);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_TRUE(events[0].footprint_ok);
  EXPECT_DOUBLE_EQ(planner.pre_spin(), 0.0);
}

// The start turn and recorded floor objects (fake world 2026-12-11, p3_random seed 1: a plan-anyway turn pushed a
// bottle). Same turn as above (about 180 deg, the shorter way left). An object 0.28 m away at -100 deg (its disc
// 0.05 m plus a cell): the rear-right corner (0.263 m) passes it turning left, turning right only the side (0.16 m)
// comes round to it. The wall cell of the test above on the other side.
TEST_F(Window, PlannerStartTurnSeesRecordedObjects)
{
  make();
  PathPlanner planner(*node, [this](const Event & e) {events.push_back(e);}, *robot, grid);
  auto m = open_map();
  grid.set_map(m);
  grid.set_objects({{-0.049, -0.276}});
  grid.update();
  set_pose(0.0, 0.0, 0.0);
  planner.start(1, Pose2D{-0.6, 0.0, M_PI}, false);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_TRUE(events[0].footprint_ok);
  EXPECT_LT(planner.pre_spin(), -M_PI + 0.05);     // right round, off the object
  EXPECT_GT(planner.pre_spin(), -M_PI - 0.25);
  EXPECT_FALSE(planner.start_turn_hits_object());
  // An object either side: blocked, and it would push one either way
  grid.set_objects({{-0.049, -0.276}, {-0.049, 0.276}});
  grid.update();
  events.clear();
  planner.start(2, Pose2D{-0.6, 0.0, M_PI}, false);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_FALSE(events[0].footprint_ok);
  EXPECT_TRUE(planner.start_turn_blocked());
  EXPECT_TRUE(planner.start_turn_hits_object());
  EXPECT_DOUBLE_EQ(planner.pre_spin(), 0.0);
  // The object on the right, a wall on the left: blocked, but planned anyway it turns along the wall, off the object
  m.data[static_cast<int>(std::floor((0.246 + 1.5) / 0.03)) * 100 + static_cast<int>(std::floor((-0.043 + 1.0) / 0.03))] = 100;
  grid.set_map(m);
  grid.set_objects({{-0.049, -0.276}});
  grid.update();
  events.clear();
  planner.start(3, Pose2D{-0.6, 0.0, M_PI}, false);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_FALSE(events[0].footprint_ok);
  EXPECT_TRUE(planner.start_turn_blocked());
  EXPECT_FALSE(planner.start_turn_hits_object());
  EXPECT_LT(planner.pre_spin(), -M_PI + 0.05);
}

TEST_F(Window, PlannerStartTurnObjectsCanBeTurnedOff)
{
  make({rclcpp::Parameter("path_planner.start_turn.objects", false)});
  PathPlanner planner(*node, [this](const Event & e) {events.push_back(e);}, *robot, grid);
  grid.set_map(open_map());
  grid.set_objects({{-0.049, -0.276}, {-0.049, 0.276}});
  grid.update();
  set_pose(0.0, 0.0, 0.0);
  planner.start(1, Pose2D{-0.6, 0.0, M_PI}, false);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_TRUE(events[0].footprint_ok);
  EXPECT_FALSE(planner.start_turn_hits_object());
  EXPECT_DOUBLE_EQ(planner.pre_spin(), 0.0);
}

TEST_F(Window, PlannerStartTurnCheckCanBeTurnedOff)
{
  make({rclcpp::Parameter("path_planner.start_turn.check", false)});
  PathPlanner planner(*node, [this](const Event & e) {events.push_back(e);}, *robot, grid);
  auto m = open_map();
  m.data[static_cast<int>(std::floor((-0.246 + 1.5) / 0.03)) * 100 + static_cast<int>(std::floor((-0.043 + 1.0) / 0.03))] = 100;
  m.data[static_cast<int>(std::floor((0.246 + 1.5) / 0.03)) * 100 + static_cast<int>(std::floor((-0.043 + 1.0) / 0.03))] = 100;
  grid.set_map(m);
  grid.update();
  set_pose(0.0, 0.0, 0.0);
  planner.start(1, Pose2D{-0.6, 0.0, M_PI}, false);
  ASSERT_EQ(events.size(), 1u);
  EXPECT_TRUE(events[0].footprint_ok);
  EXPECT_DOUBLE_EQ(planner.pre_spin(), 0.0);
}
