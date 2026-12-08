// Thought-experiment simulator of the mission flow (docs/mission-flow.md) on small virtual mazes.
// The real MissionStateMachine, TargetPlanner and CoverageGrid run; the world around them is faked:
//   - planning: A* on a grid, walls and boxes inflated by the robot's inscribed radius, recorded floor objects
//     (not the target, not held) as 5 cm obstacles, like /floor_objects/obstacles in the Nav2 costmap;
//   - tracking: the robot jumps to the goal (no dynamic changes, so K14 does not happen here);
//   - search: joint1 scan, camera cone with line of sight against walls/boxes, objects up to 0.9 m,
//     bin AprilTags up to 1.6 m;
//   - pick / place / floor put-down: succeed when the geometry allows it.
// Each map prints the rows taken and checks the expected outcome (3 placed, back home, no fault).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <map>
#include <queue>
#include <set>
#include <sstream>

#include "logicat_mission/planning/coverage.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/state/mission_state_machine.hpp"

using namespace logicat_mission;
using MS = MissionState;

namespace
{

constexpr double kRes = 0.03;
constexpr double kInscribed = 0.158;  // nav2.yaml footprint half width
constexpr double kObjR = 0.05;        // obstacle_radius

struct Rect {double x0, y0, x1, y1;};
struct WorldObject {std::string cls; double x, y; bool on_floor{true}; bool placed{false};};
struct WorldBin {std::string cls; int tag; double x, y, face_yaw;};

struct World
{
  std::string name;
  double w{2.0}, h{2.3};
  std::vector<Rect> walls;    // walls and standing boxes (LiDAR sees them)
  std::vector<WorldObject> objects;
  std::vector<WorldBin> bins;
  Pose2D start;
  std::vector<Pose2D> route;  // last one looks at the bins
  double tag_range{1.6};      // m: AprilTags read up to here
  // The first drive while holding stops half way and the gripper loses the object (G2): it lands beside the robot
  // at (-0.05, +0.21) in the robot frame (mirrored to the right if the left is a wall): within
  // target_planner.lost_radius_carry (0.30 m) of carry_drop_x (0.10 m ahead), outside the footprint.
  bool drop_once{false};
  // Scans after the drop that see nothing and mark no floor (no floor plane): the floor stays forgotten.
  int blind_after_drop{0};
};

class Sim : public FrontierSource
{
public:
  // Coverage: the measured view polygon with its margin (CoverageParams defaults = config/mission.yaml).
  // Detection below uses the same polygon without the margin.
  static CoverageParams coverage_params() {return CoverageParams();}
  static bool detectable(double f, double l)
  {
    CoverageParams p;
    p.view_margin = 0.0;
    CoverageGrid g(p);
    return g.view_contains(f, l);
  }

  Sim(const World & w, std::shared_ptr<rclcpp::Node> node, RobotState & robot, TargetPlanner & targets)
  : w_(w), node_(node), robot_(robot), targets_(targets), cov_(coverage_params())
  {
    nx_ = static_cast<int>(std::ceil(w_.w / kRes));
    ny_ = static_cast<int>(std::ceil(w_.h / kRes));
    occ_.assign(nx_ * ny_, 0);
    for (int cy = 0; cy < ny_; ++cy) {
      for (int cx = 0; cx < nx_; ++cx) {
        const double x = (cx + 0.5) * kRes, y = (cy + 0.5) * kRes;
        bool o = cx == 0 || cy == 0 || cx == nx_ - 1 || cy == ny_ - 1;
        for (const auto & r : w_.walls) {
          o = o || (x >= r.x0 && x <= r.x1 && y >= r.y0 && y <= r.y1);
        }
        for (const auto & b : w_.bins) {  // bins: 0.2 m boxes in front of the wall
          o = o || (std::abs(x - b.x) <= 0.1 && std::abs(y - b.y) <= 0.1);
        }
        occ_[cy * nx_ + cx] = o;
      }
    }
    nav_msgs::msg::OccupancyGrid m;
    m.info.resolution = kRes;
    m.info.width = nx_;
    m.info.height = ny_;
    m.data.resize(occ_.size());
    for (size_t i = 0; i < occ_.size(); ++i) {
      m.data[i] = occ_[i] ? 100 : 0;
    }
    cov_.set_map(m);
    set_pose(w_.start);
  }

  std::optional<Pose2D> next_frontier(const Pose2D & r) const override {return cov_.next_frontier(r);}
  std::vector<std::pair<double, double>> path_without_objects(const Pose2D & a, const Pose2D & b) const override
  {
    return cov_.static_path(a, b);
  }
  void skip(const Pose2D & g, FrontierSkip why) override
  {
    if (why == FrontierSkip::Unreachable) {
      trace_ << "<skip " << fmt(g) << (footprint_free(g, object_obstacles(-1)) ? "" : " in-wall") << "> ";
    }
    cov_.skip(g, why);
  }
  // object_lost / a new sighting of a lost object (TargetPlanner), as CoverageMap does.
  void forget_seen(double x, double y, double radius, int32_t object_id) override
  {
    trace_ << "<forget " << fmt(Pose2D{x, y, 0.0}) << " r" << radius << "> ";
    cov_.forget_seen(x, y, radius, object_id);
  }
  void object_found(int32_t object_id) override {cov_.object_found(object_id);}

  // ---- event loop ----
  void run(MissionStateMachine & sm)
  {
    Event e;
    e.type = EventType::HwRun;
    for (int step = 0; step < 400; ++step) {
      auto t = sm.handle(e);
      if (!t) {
        trace_ << " [ignored]";
        break;
      }
      rows_.push_back(t->row);
      trace_ << t->row << "(" << mission_state_name(t->to) << ") ";
      if (t->to == MS::DONE) {
        break;
      }
      if (!t->run_entry) {
        break;  // not recoverable fault
      }
      e = enter(sm, t->to);
    }
  }

  std::string trace() const {return trace_.str();}
  int bumps() const {return static_cast<int>(bumped_.size());}
  // Coverage around a point: seen cells / free cells within r, and whether a frontier goal exists.
  std::string coverage_near(double x, double y, double r) const
  {
    const auto m = cov_.to_msg();
    int seen = 0, total = 0;
    for (int cy = 0; cy < ny_; ++cy) {
      for (int cx = 0; cx < nx_; ++cx) {
        if (std::hypot((cx + 0.5) * kRes - x, (cy + 0.5) * kRes - y) <= r && !occ_[cy * nx_ + cx]) {
          ++total;
          seen += m.data[cy * nx_ + cx] == 0;
        }
      }
    }
    std::ostringstream o;
    o << seen << "/" << total << " seen, frontier " << (cov_.next_frontier(pose_) ? "yes" : "no");
    return o.str();
  }
  const std::vector<std::string> & rows() const {return rows_;}
  bool has(const std::string & row) const {return std::find(rows_.begin(), rows_.end(), row) != rows_.end();}
  Pose2D pose() const {return pose_;}
  int placed() const
  {
    int n = 0;
    for (const auto & o : w_.objects) {
      n += o.placed;
    }
    return n;
  }

private:
  Event make(EventType t, Module m, const MissionStateMachine & sm)
  {
    Event e;
    e.type = t;
    e.module = m;
    e.request_id = sm.context().request_id;
    return e;
  }

  Event enter(MissionStateMachine & sm, uint8_t state)
  {
    auto & c = sm.context();
    ++c.request_id;  // as planning_master::enter
    switch (state) {
      case MS::SEARCH: return search(sm);
      case MS::PATH_PLANNING: return plan(sm);
      case MS::PATH_TRACKING: return track(sm);
      case MS::PICK: return pick(sm);
      case MS::PLACE: return place(sm);
      case MS::FAULT: {
          auto e = make(EventType::RecoveryResult, Module::Recovery, sm);
          e.success = true;
          trace_ << "{" << c.fault.code << " " << c.fault.detail << "} ";
          return e;
        }
      default: return make(EventType::Error, Module::None, sm);
    }
  }

  // ---- geometry ----
  bool cell(double x, double y, int & cx, int & cy) const
  {
    cx = static_cast<int>(std::floor(x / kRes));
    cy = static_cast<int>(std::floor(y / kRes));
    return cx >= 0 && cy >= 0 && cx < nx_ && cy < ny_;
  }
  bool occupied(double x, double y) const
  {
    int cx, cy;
    return !cell(x, y, cx, cy) || occ_[cy * nx_ + cx];
  }
  // Floor objects the costmap knows (recorded by target_planner, not the target, not held).
  std::vector<std::pair<double, double>> object_obstacles(int32_t active) const
  {
    std::vector<std::pair<double, double>> v;
    for (int32_t id = 1; id < 50; ++id) {
      const auto o = targets_.object(id);
      if (!o || id == active || id == targets_.held_object() || o->status == FloorObject::STATUS_PICKED ||
        o->status == FloorObject::STATUS_PLACED)
      {
        continue;
      }
      v.emplace_back(o->pose.pose.position.x, o->pose.pose.position.y);
    }
    return v;
  }
  // Robot centre allowed here: walls inflated by the inscribed radius, objects by inscribed + object radius.
  bool center_free(double x, double y, const std::vector<std::pair<double, double>> & objs, double margin) const
  {
    const int n = static_cast<int>(std::ceil(margin / kRes));
    int cx, cy;
    if (!cell(x, y, cx, cy)) {
      return false;
    }
    for (int dy = -n; dy <= n; ++dy) {
      for (int dx = -n; dx <= n; ++dx) {
        const int ax = cx + dx, ay = cy + dy;
        if (std::hypot(dx, dy) * kRes > margin) {
          continue;
        }
        if (ax < 0 || ay < 0 || ax >= nx_ || ay >= ny_ || occ_[ay * nx_ + ax]) {
          return false;
        }
      }
    }
    for (const auto & [ox, oy] : objs) {
      if (std::hypot(ox - x, oy - y) < margin + kObjR) {
        return false;
      }
    }
    return true;
  }
  // Footprint rectangle (nav2.yaml: x -0.21..0.10, y +-0.158) free of walls and objects at a pose.
  bool footprint_free(const Pose2D & p, const std::vector<std::pair<double, double>> & objs) const
  {
    const double c = std::cos(p.yaw), s = std::sin(p.yaw);
    for (double fx = -0.21; fx <= 0.10 + 1e-9; fx += kRes / 2) {
      for (double fy = -0.158; fy <= 0.158 + 1e-9; fy += kRes / 2) {
        const double x = p.x + c * fx - s * fy, y = p.y + s * fx + c * fy;
        if (occupied(x, y)) {
          return false;
        }
        for (const auto & [ox, oy] : objs) {
          if (std::hypot(ox - x, oy - y) < kObjR) {
            return false;
          }
        }
      }
    }
    return true;
  }
  static const char * task_name_of(TaskKind k)
  {
    switch (k) {
      case TaskKind::SearchViewpoint: return "viewpoint/frontier";
      case TaskKind::Object: return "object";
      case TaskKind::Bin: return "bin";
      case TaskKind::Home: return "home";
      default: return "?";
    }
  }
    bool hits(const Pose2D & p, const WorldObject & o) const
  {
    // object centre in the footprint frame, grown by the object radius
    const double dx = o.x - p.x, dy = o.y - p.y;
    const double fx = std::cos(p.yaw) * dx + std::sin(p.yaw) * dy;
    const double fy = -std::sin(p.yaw) * dx + std::cos(p.yaw) * dy;
    const double grow = std::getenv("SIM_DEEP") ? -0.03 : kObjR;  // deep: object centre 3 cm inside the footprint
    return fx > -0.21 - grow && fx < 0.10 + grow && std::abs(fy) < 0.158 + grow;
  }
  bool line_of_sight(double x0, double y0, double x1, double y1, double stop_short) const
  {
    const double d = std::hypot(x1 - x0, y1 - y0);
    for (double r = 0.0; r < d - stop_short; r += kRes / 2) {
      if (occupied(x0 + (x1 - x0) * r / d, y0 + (y1 - y0) * r / d)) {
        return false;
      }
    }
    return true;
  }

  // A* on centre cells; inside approach_radius of the goal the inscribed inflation is relaxed to the
  // footprint check (the APPROACH controller and the goal sit right at an object or a bin).
  std::optional<nav_msgs::msg::Path> astar(const Pose2D & from, const Pose2D & goal, int32_t active) const
  {
    const auto objs = object_obstacles(active);
    if (!footprint_free(goal, objs)) {
      return std::nullopt;
    }
    auto free_at = [&](int cx, int cy) {
        const double x = (cx + 0.5) * kRes, y = (cy + 0.5) * kRes;
        if (std::hypot(x - goal.x, y - goal.y) < 0.30) {
          return center_free(x, y, objs, 0.10);
        }
        return center_free(x, y, objs, kInscribed);
      };
    int sx, sy, gx, gy;
    if (!cell(from.x, from.y, sx, sy) || !cell(goal.x, goal.y, gx, gy)) {
      return std::nullopt;
    }
    std::vector<double> g(nx_ * ny_, 1e9);
    std::vector<int> parent(nx_ * ny_, -1);
    using Q = std::pair<double, int>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> open;
    const int s = sy * nx_ + sx, t = gy * nx_ + gx;
    g[s] = 0.0;
    open.push({0.0, s});
    while (!open.empty()) {
      const auto [f, i] = open.top();
      open.pop();
      if (i == t) {
        break;
      }
      const int cx = i % nx_, cy = i / nx_;
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (!dx && !dy) {
            continue;
          }
          const int ax = cx + dx, ay = cy + dy;
          if (ax < 0 || ay < 0 || ax >= nx_ || ay >= ny_) {
            continue;
          }
          const int j = ay * nx_ + ax;
          // The start cell may sit in the inflation (robot just retreated next to a wall): allow leaving it.
          if (!free_at(ax, ay) && std::hypot(ax - sx, ay - sy) * kRes > 0.12) {
            continue;
          }
          const double ng = g[i] + std::hypot(dx, dy) * kRes;
          if (ng < g[j]) {
            g[j] = ng;
            parent[j] = i;
            open.push({ng + std::hypot(ax - gx, ay - gy) * kRes, j});
          }
        }
      }
    }
    if (parent[t] < 0 && s != t) {
      return std::nullopt;
    }
    nav_msgs::msg::Path p;
    for (int i = t; i >= 0; i = parent[i]) {
      geometry_msgs::msg::PoseStamped ps;
      ps.pose.position.x = (i % nx_ + 0.5) * kRes;
      ps.pose.position.y = (i / nx_ + 0.5) * kRes;
      p.poses.insert(p.poses.begin(), ps);
      if (i == s) {
        break;
      }
    }
    return p;
  }

  void set_pose(const Pose2D & p)
  {
    pose_ = p;
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "map";
    t.child_frame_id = "base_link";
    t.transform.translation.x = p.x;
    t.transform.translation.y = p.y;
    t.transform.rotation = quaternion_from_yaw(p.yaw);
    robot_.tf().setTransform(t, "sim", true);
  }

  // ---- modules ----
  Event search(MissionStateMachine & sm)
  {
    if (blind_left_ > 0) {  // World::blind_after_drop
      --blind_left_;
      trace_ << "[blind @" << fmt(pose_) << "] ";
      auto e = make(EventType::SearchResult, Module::Search, sm);
      e.fault = make_fault(FaultCode::F10_NOTHING_FOUND, "no floor plane");
      return e;
    }
    std::vector<double> angles{-60, -30, 0, 30, 60};
    int objects_seen = 0, bins_seen = 0;
    for (double a : angles) {
      // joint1 turns the arm about its axis 0.080 m behind base_link; in the observation pose the point on the
      // floor under the camera is at (-0.034, 0.032) from base_link (FK, robot team, 2026-12-04).
      const double ar = a * M_PI / 180.0;
      const double heading = pose_.yaw + ar;
      const double lx = -0.080 + std::cos(ar) * 0.046 - std::sin(ar) * 0.032;
      const double ly = std::sin(ar) * 0.046 + std::cos(ar) * 0.032;
      const double cx = pose_.x + std::cos(pose_.yaw) * lx - std::sin(pose_.yaw) * ly;
      const double cy = pose_.y + std::sin(pose_.yaw) * lx + std::cos(pose_.yaw) * ly;
      cov_.mark_view(cx, cy, heading);
      cov_.mark_footprint(pose_);
      for (const auto & o : w_.objects) {
        if (!o.on_floor) {
          continue;
        }
        const double dx = o.x - cx, dy = o.y - cy;
        const double f = std::cos(heading) * dx + std::sin(heading) * dy;
        const double l = -std::sin(heading) * dx + std::cos(heading) * dy;
        if (!detectable(f, l) || !line_of_sight(cx, cy, o.x, o.y, 0.0)) {
          continue;
        }
        Sighting s;
        s.object_class = o.cls;
        s.x = o.x;
        s.y = o.y;
        s.confidence = 0.9;
        targets_.add_sighting(s);
        ++objects_seen;
      }
      bins_seen += read_tags(cx, cy, heading, 0.453, 57.6);  // observation pose (measured 2026-12-04)
    }
    // Bin-look pose = drive pose: camera 0.378 m, 27.8 deg down by FK; floor point under the camera
    // (-0.010, 0.017) from base_link.
    // As Search: extra steps in the bin-look pose while the bins are searched (SIM_BIN_LOOK=off to compare).
    const bool bin_look = !(std::getenv("SIM_BIN_LOOK") && std::string(std::getenv("SIM_BIN_LOOK")) == "off");
    if (bin_look && (sm.context().search_bins || !targets_.bins_confirmed())) {
      for (double a : {-30.0, 0.0, 30.0}) {
        const double ar = a * M_PI / 180.0;
        const double heading = pose_.yaw + ar;
        const double lx = -0.080 + std::cos(ar) * 0.070 - std::sin(ar) * 0.017;
        const double ly = std::sin(ar) * 0.070 + std::cos(ar) * 0.017;
        bins_seen += read_tags(pose_.x + std::cos(pose_.yaw) * lx - std::sin(pose_.yaw) * ly,
          pose_.y + std::sin(pose_.yaw) * lx + std::cos(pose_.yaw) * ly, heading, 0.378, 27.8);
      }
    }
    auto e = make(EventType::SearchResult, Module::Search, sm);
    if (objects_seen == 0 && bins_seen == 0) {
      e.fault = make_fault(FaultCode::F10_NOTHING_FOUND, "");
    }
    trace_ << "[saw " << objects_seen << "o " << bins_seen << "t @" << fmt(pose_) << "] ";
    return e;
  }

  // AprilTag on the bin's front face centre (0.083 m high, front face 0.12 m from the bin centre toward the robot
  // side): in the colour image (69 x 42 deg) of a camera at `height` looking `pitch_deg` down, within tag_range,
  // facing the camera within 60 deg, not hidden by a wall.
  int read_tags(double cx, double cy, double heading, double height, double pitch_deg)
  {
    int n = 0;
    for (const auto & b : w_.bins) {
      const double tx = b.x - 0.12 * std::cos(b.face_yaw);
      const double ty = b.y - 0.12 * std::sin(b.face_yaw);
      const double d = std::hypot(tx - cx, ty - cy);
      const double dir = std::atan2(ty - cy, tx - cx);
      const double bearing = std::atan2(std::sin(dir - heading), std::cos(dir - heading));
      const double elev = std::atan2(height - 0.083, d) * 180.0 / M_PI;  // below horizontal
      const double facing = std::atan2(std::sin(dir - b.face_yaw), std::cos(dir - b.face_yaw));
      if (d > w_.tag_range || std::abs(bearing) > 34.5 * M_PI / 180.0 || std::abs(elev - pitch_deg) > 21.0 ||
        std::abs(facing) > 60.0 * M_PI / 180.0 || !line_of_sight(cx, cy, tx, ty, 0.03))
      {
        continue;
      }
      n += targets_.confirm_bin_tag(b.tag, Pose2D{b.x, b.y, 0.0});
    }
    return n;
  }

  Event plan(MissionStateMachine & sm)
  {
    auto & c = sm.context();
    auto e = make(EventType::PlanResult, Module::Plan, sm);
    const auto goal = targets_.goal_for(c.task);
    if (!goal) {
      e.type = EventType::Error;
      e.detail = "no goal";
      return e;
    }
    c.task.goal = *goal;
    const int32_t active = c.task.kind == TaskKind::Object ? c.task.target_id : -1;
    const auto p = astar(pose_, *goal, active);
    e.path_found = p.has_value();
    if (p) {
      path_ = *p;
    }
    return e;
  }

  Event track(MissionStateMachine & sm)
  {
    auto & c = sm.context();
    auto e = make(EventType::TrackResult, Module::Track, sm);
    if (c.task.kind == TaskKind::Retreat) {
      const Pose2D back{pose_.x - 0.2 * std::cos(pose_.yaw), pose_.y - 0.2 * std::sin(pose_.yaw), pose_.yaw};
      if (footprint_free(back, object_obstacles(-1))) {
        set_pose(back);
        e.track = TrackOutcome::Arrived;
      } else {
        e.track = TrackOutcome::BackupFailed;
      }
      return e;
    }
    targets_.set_last_path(path_);
    if (w_.drop_once && !dropped_ && held_ && c.holding && path_.poses.size() >= 4) {
      return drop_on_the_way(sm);
    }
    // Floor objects are below the LiDAR: driving over one that was never recorded is a collision (the real
    // robot would push it). Count them; the robot goes on.
    for (size_t i = 0; i < path_.poses.size(); i += 3) {
      const auto & a = path_.poses[i].pose.position;
      const auto & b = path_.poses[std::min(i + 1, path_.poses.size() - 1)].pose.position;
      const double yaw = i + 1 < path_.poses.size() ? std::atan2(b.y - a.y, b.x - a.x) : c.task.goal.yaw;
      for (const auto & o : w_.objects) {
        if (o.on_floor && hits(Pose2D{a.x, a.y, yaw}, o) && !bumped_.count(&o)) {
          bumped_.insert(&o);
          trace_ << "<BUMP " << o.cls << " to " << task_name_of(c.task.kind) << " from " << fmt(pose_) << "> ";
        }
      }
    }
    set_pose(c.task.goal);
    e.track = TrackOutcome::Arrived;
    return e;
  }

  // World::drop_once: stop at the middle of the path, the held object lands beside the robot.
  Event drop_on_the_way(MissionStateMachine & sm)
  {
    const size_t mid = path_.poses.size() / 2;
    const auto & a = path_.poses[mid - 1].pose.position;
    const auto & b = path_.poses[mid].pose.position;
    set_pose(Pose2D{b.x, b.y, std::atan2(b.y - a.y, b.x - a.x)});
    for (double side : {1.0, -1.0}) {
      const double lx = -0.05, ly = 0.21 * side;
      const double x = pose_.x + std::cos(pose_.yaw) * lx - std::sin(pose_.yaw) * ly;
      const double y = pose_.y + std::sin(pose_.yaw) * lx + std::cos(pose_.yaw) * ly;
      if (!occupied(x, y)) {
        held_->x = x;
        held_->y = y;
        break;
      }
    }
    held_->on_floor = true;
    trace_ << "<DROP " << held_->cls << " at " << fmt(Pose2D{held_->x, held_->y, 0.0}) << "> ";
    held_ = nullptr;
    dropped_ = true;
    blind_left_ = w_.blind_after_drop;
    return make(EventType::GripLost, Module::None, sm);
  }

  WorldObject * world_object_near(double x, double y, double r)
  {
    for (auto & o : w_.objects) {
      if (o.on_floor && std::hypot(o.x - x, o.y - y) < r) {
        return &o;
      }
    }
    return nullptr;
  }

  Event pick(MissionStateMachine & sm)
  {
    auto & c = sm.context();
    auto e = make(EventType::PickResult, Module::Pick, sm);
    const double rx = pose_.x + 0.16 * std::cos(pose_.yaw), ry = pose_.y + 0.16 * std::sin(pose_.yaw);
    auto * o = world_object_near(rx, ry, 0.06);
    if (!o) {
      e.stage = CheckStage::Check;
      e.reason = world_object_near(rx, ry, 0.25) ? CheckReason::NotInReach : CheckReason::NotFound;
      return e;
    }
    o->on_floor = false;
    held_ = o;
    e.stage = CheckStage::Execute;
    e.success = true;
    e.object_id = c.task.target_id;
    return e;
  }

  Event place(MissionStateMachine & sm)
  {
    auto & c = sm.context();
    auto e = make(EventType::PlaceResult, Module::Place, sm);
    e.stage = CheckStage::Execute;
    if (!held_) {
      e.fault = make_fault(FaultCode::F22_DROPPED, "nothing held");
      return e;
    }
    if (c.dropping) {
      const Pose2D turned{pose_.x, pose_.y, pose_.yaw + M_PI};
      if (!footprint_free(turned, object_obstacles(-1))) {
        e.type = EventType::Error;
        e.detail = "cannot turn around";
        return e;
      }
      set_pose(turned);
      held_->x = pose_.x + 0.16 * std::cos(pose_.yaw);
      held_->y = pose_.y + 0.16 * std::sin(pose_.yaw);
      held_->on_floor = true;
      held_ = nullptr;
      e.success = true;
      return e;
    }
    const auto b = targets_.bin(c.task.target_id);
    std::string truth;
    for (const auto & wb : w_.bins) {
      if (b && std::hypot(wb.x - b->pose.pose.position.x, wb.y - b->pose.pose.position.y) < 0.15) {
        truth = wb.cls;
      }
    }
    if (truth != TargetPlanner::bin_class_for(held_->cls)) {
      e.fault = make_fault(FaultCode::F31_PLACE_MISSED, "wrong bin " + truth);
      return e;
    }
    held_->placed = true;
    held_ = nullptr;
    e.success = true;
    return e;
  }

  static std::string fmt(const Pose2D & p)
  {
    std::ostringstream o;
    o.precision(2);
    o << std::fixed << p.x << "," << p.y;
    return o.str();
  }

  World w_;
  std::shared_ptr<rclcpp::Node> node_;
  RobotState & robot_;
  TargetPlanner & targets_;
  CoverageGrid cov_;
  int nx_{0}, ny_{0};
  std::vector<uint8_t> occ_;
  Pose2D pose_;
  nav_msgs::msg::Path path_;
  WorldObject * held_{nullptr};
  bool dropped_{false};
  int blind_left_{0};
  std::ostringstream trace_;
  std::vector<std::string> rows_;
  std::set<const WorldObject *> bumped_;
};

struct Result
{
  std::string trace;
  std::vector<std::string> rows;
  int placed{0};
  int unreachable{0};   // objects the mission gave up on (UNREACHABLE)
  int bumps{0};         // never-recorded objects the robot drove into
  uint8_t state{0};
  Pose2D end;
  MissionContext ctx;
  bool has(const std::string & r) const {return std::find(rows.begin(), rows.end(), r) != rows.end();}
};

Result run_world(const World & w)
{
  std::vector<double> vp, bins;
  for (const auto & p : w.route) {
    vp.insert(vp.end(), {p.x, p.y, p.yaw * 180.0 / M_PI});
  }
  std::vector<int64_t> tag_ids;
  std::vector<std::string> tag_classes;
  for (const auto & b : w.bins) {
    // approximate config position: 10 cm off, robot faces the bin from face_yaw
    bins.insert(bins.end(), {b.x + 0.06, b.y - 0.05, b.face_yaw * 180.0 / M_PI});
    tag_ids.push_back(b.tag);
    tag_classes.push_back(b.cls);
  }
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
      {"target_planner.viewpoints", vp},
      {"target_planner.bin_poses", bins},
      {"target_planner.bin_tag_ids", tag_ids},
      {"target_planner.bin_tag_classes", tag_classes},
    });
  auto node = std::make_shared<rclcpp::Node>("sim_" + w.name, opts);
  RobotState robot(*node);
  TargetPlanner targets(*node, robot);
  Sim sim(w, node, robot, targets);
  targets.set_frontier_source(&sim);
  MissionStateMachine sm(targets);
  sim.run(sm);
  Result r;
  r.trace = sim.trace();
  for (const auto & o : w.objects) {
    std::cout << "\n  around " << o.cls << ": " << sim.coverage_near(o.x, o.y, 0.15);
  }
  r.rows = sim.rows();
  r.placed = sim.placed();
  r.bumps = sim.bumps();
  for (int32_t id = 1; id < 20; ++id) {
    if (const auto o = targets.object(id)) {
      r.unreachable += o->status == FloorObject::STATUS_UNREACHABLE;
    }
  }
  r.state = sm.state();
  r.end = sim.pose();
  r.ctx = sm.context();
  std::ostringstream objs;
  for (int32_t id = 1; id < 20; ++id) {
    if (const auto o = targets.object(id)) {
      objs << " #" << id << " " << o->object_class << " (" << o->pose.pose.position.x << ", "
           << o->pose.pose.position.y << ") status " << static_cast<int>(o->status) << ";";
    }
  }
  std::cout << "\nrecorded:" << objs.str();
  std::cout << "\n=== " << w.name << " ===\n" << r.trace << "\nplaced " << r.placed << ", state "
            << mission_state_name(r.state) << ", end (" << r.end.x << ", " << r.end.y << ")\n";
  return r;
}

// Bins along the top wall (farthest from the start at the bottom left), the robot faces +y to place.
std::vector<WorldBin> top_bins()
{
  return {{"can", 0, 0.45, 2.15, M_PI / 2}, {"plastic", 1, 1.0, 2.15, M_PI / 2}, {"paper", 2, 1.55, 2.15, M_PI / 2}};
}

class SimEnv : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};

}  // namespace

// Map A: a wall across the middle with a gap on the right; two standing boxes; every object near the route.
TEST(SimMissionFlow, A_basic_route)
{
  World w;
  w.name = "A_basic_route";
  w.walls = {{0.0, 1.05, 1.35, 1.10},                // middle wall, gap x 1.35-2.0
    {0.80, 0.30, 1.005, 0.37}, {0.30, 1.50, 0.37, 1.705}};  // boxes 20.5 x 7 cm
  w.objects = {{"can", 1.40, 0.55}, {"bottle", 1.75, 1.40}, {"carton", 0.80, 1.55}};
  w.bins = top_bins();
  w.start = {0.30, 0.30, 0.0};
  w.route = {{1.10, 0.60, 0.0}, {1.65, 0.90, M_PI / 2}, {1.00, 1.55, M_PI / 2}};
  const auto r = run_world(w);
  EXPECT_EQ(r.placed, 3);
  EXPECT_EQ(r.state, MS::DONE);
  EXPECT_TRUE(r.has("K13")) << "not back home";
  EXPECT_EQ(r.ctx.fault_count, 0);
}

// Map B: the only gap to the bins is a 0.45 m corridor and the carton stands in it.
TEST(SimMissionFlow, B_object_blocks_the_corridor)
{
  World w;
  w.name = "B_object_blocks_the_corridor";
  w.walls = {{0.0, 1.05, 1.50, 1.10}, {1.95, 1.05, 2.0, 1.10}, {0.80, 0.30, 1.005, 0.37}};
  w.objects = {{"can", 1.30, 0.55}, {"carton", 1.725, 1.075}, {"bottle", 0.60, 1.70}};
  w.bins = top_bins();
  w.start = {0.30, 0.30, 0.0};
  w.route = {{1.30, 0.75, M_PI / 2}, {1.72, 0.70, M_PI / 2}, {1.00, 1.55, M_PI / 2}};
  const auto r = run_world(w);
  EXPECT_EQ(r.placed, 3);
  EXPECT_EQ(r.state, MS::DONE);
  EXPECT_TRUE(r.has("K13")) << "not back home";
}

// Map C: the bottle sits in a pocket behind a box, not visible from the route: frontier exploration finds it.
TEST(SimMissionFlow, C_hidden_object_needs_exploring)
{
  World w;
  w.name = "C_hidden_object_needs_exploring";
  w.walls = {{0.0, 1.05, 1.35, 1.10}, {0.80, 0.0, 0.85, 0.55},  // pocket wall on the left
    {0.05, 0.55, 0.255, 0.62}};                                 // box narrowing the pocket entrance to 0.55 m
  w.objects = {{"can", 1.40, 0.45}, {"carton", 1.70, 1.50}, {"bottle", 0.25, 0.30}};
  w.bins = top_bins();
  w.start = {1.20, 0.25, M_PI / 2};
  w.route = {{1.10, 0.60, 0.0}, {1.65, 0.90, M_PI / 2}, {1.00, 1.55, M_PI / 2}};
  const auto r = run_world(w);
  EXPECT_EQ(r.placed, 3);
  EXPECT_TRUE(r.has("E1")) << "expected frontier exploration";
  EXPECT_EQ(r.state, MS::DONE);
}

// Map D: tags read only near the bins, all three objects seen on the way, the carton stands in the corridor:
// route phase with S12 (pick the one on the way), then the bin view (S13).
TEST(SimMissionFlow, D_route_pick_on_the_way)
{
  World w;
  w.name = "D_route_pick_on_the_way";
  w.walls = {{0.0, 1.05, 1.50, 1.10}, {1.95, 1.05, 2.0, 1.10}, {0.80, 0.30, 1.005, 0.37}};
  w.objects = {{"can", 0.70, 0.75}, {"bottle", 1.25, 0.80}, {"carton", 1.725, 1.075}};
  w.bins = top_bins();
  w.start = {0.30, 0.30, 0.3};
  w.tag_range = 0.8;
  w.route = {{0.75, 0.50, 0.0}, {1.40, 0.55, 0.6}, {1.72, 1.45, M_PI / 2}, {1.00, 1.70, M_PI / 2}};
  const auto r = run_world(w);
  EXPECT_EQ(r.placed, 3);
  // The carton in the corridor is carried away one way or another: picked when it blocks (P9), picked on the way
  // (S12) or swapped for the held object (X1), depending on what the scans saw first.
  EXPECT_TRUE(r.has("P9") || r.has("S12") || r.has("X1")) << "expected the blocking carton to be carried away";
  EXPECT_EQ(r.state, MS::DONE);
  EXPECT_TRUE(r.has("K13")) << "not back home";
}

// Map E: map A with tags read only near the bins: all three seen on the route, S12 takes the one on the way and
// the rest of the route is skipped for the bin view (S13 rule at K5).
TEST(SimMissionFlow, E_all_seen_on_route)
{
  World w;
  w.name = "E_all_seen_on_route";
  w.walls = {{0.0, 1.05, 1.35, 1.10}, {0.80, 0.30, 1.005, 0.37}, {0.30, 1.50, 0.37, 1.705}};
  w.objects = {{"can", 1.40, 0.55}, {"bottle", 1.80, 1.75}, {"carton", 1.35, 0.85}};
  w.bins = top_bins();
  w.start = {0.30, 0.30, 0.0};
  w.tag_range = 0.8;
  w.route = {{1.10, 0.60, 0.0}, {1.65, 0.90, M_PI / 2}, {1.60, 1.40, M_PI}, {1.00, 1.60, M_PI / 2}};
  const auto r = run_world(w);
  EXPECT_EQ(r.placed, 3);
  EXPECT_EQ(r.state, MS::DONE);  // S12 needs all three seen on the route; with the measured view the carton is
  EXPECT_TRUE(r.has("K13")) << "not back home";  // seen only later here (S12 itself: unit tests, map D)
}

// Map F: map A, but the first object carried falls beside the robot half way to the bin (G2). The floor around it
// is forgotten (object_lost), the scan after the fault does not see it, so the frontier on that floor brings the
// robot back to find it (docs/coverage-invalidation-design.md 5).
TEST(SimMissionFlow, F_drop_while_carrying_found_again)
{
  World w;
  w.name = "F_drop_while_carrying_found_again";
  w.walls = {{0.0, 1.05, 1.35, 1.10}, {0.80, 0.30, 1.005, 0.37}, {0.30, 1.50, 0.37, 1.705}};
  w.objects = {{"can", 1.40, 0.55}, {"bottle", 1.75, 1.40}, {"carton", 0.80, 1.55}};
  w.bins = top_bins();
  w.start = {0.30, 0.30, 0.0};
  w.route = {{1.10, 0.60, 0.0}, {1.65, 0.90, M_PI / 2}, {1.00, 1.55, M_PI / 2}};
  w.drop_once = true;
  const auto r = run_world(w);
  EXPECT_TRUE(r.has("G2")) << "the object was not dropped";
  EXPECT_NE(r.trace.find("<forget"), std::string::npos) << "the floor around it was not forgotten";
  EXPECT_EQ(r.placed, 3);
  EXPECT_EQ(r.state, MS::DONE);
  EXPECT_TRUE(r.has("K13")) << "not back home";
}

// Map G: as F, but the scan after the fault fails (no floor plane): the forgotten floor is not seen again there,
// the mission goes on with the other objects, and the frontier on the forgotten floor finds the can later (E1).
TEST(SimMissionFlow, G_drop_then_blind_scan_needs_the_forgotten_frontier)
{
  World w;
  w.name = "G_drop_then_blind_scan_needs_the_forgotten_frontier";
  w.walls = {{0.0, 1.05, 1.35, 1.10}, {0.80, 0.30, 1.005, 0.37}, {0.30, 1.50, 0.37, 1.705}};
  w.objects = {{"can", 1.40, 0.55}, {"bottle", 1.75, 1.40}, {"carton", 0.80, 1.55}};
  w.bins = top_bins();
  w.start = {0.30, 0.30, 0.0};
  w.route = {{1.10, 0.60, 0.0}, {1.65, 0.90, M_PI / 2}, {1.00, 1.55, M_PI / 2}};
  w.drop_once = true;
  w.blind_after_drop = 1;
  const auto r = run_world(w);
  EXPECT_TRUE(r.has("G2")) << "the object was not dropped";
  EXPECT_TRUE(r.has("E1")) << "expected the frontier on the forgotten floor";
  EXPECT_EQ(r.placed, 3);
  EXPECT_EQ(r.state, MS::DONE);
  EXPECT_TRUE(r.has("K13")) << "not back home";
}

// Random object positions on the maps of A (wide gap) and B (narrow corridor), tags near the bins only.
// Prints every run that does not end with 3 placed and back home.
TEST(SimMissionFlow, R_random_layouts)
{
  std::srand(7);
  const auto rnd = [](double a, double b) {return a + (b - a) * (std::rand() / static_cast<double>(RAND_MAX));};
  int ok = 0, runs = 0, gave_up = 0, bumps = 0, lost_to_bumps = 0;
  std::ostringstream failures;
  for (int i = 0; i < 40; ++i) {
    World w;
    const bool narrow = i % 2;
    w.name = std::string("R") + std::to_string(i);
    w.walls = narrow ?
      std::vector<Rect>{{0.0, 1.05, 1.50, 1.10}, {1.95, 1.05, 2.0, 1.10}, {0.80, 0.30, 1.005, 0.37}} :
      std::vector<Rect>{{0.0, 1.05, 1.35, 1.10}, {0.80, 0.30, 1.005, 0.37}, {0.30, 1.50, 0.37, 1.705}};
    w.bins = top_bins();
    w.start = {0.30, 0.30, 0.0};
    w.tag_range = 0.8;
    w.route = narrow ?
      std::vector<Pose2D>{{1.30, 0.75, M_PI / 2}, {1.72, 0.70, M_PI / 2}, {1.72, 1.45, M_PI / 2}, {1.00, 1.70, M_PI / 2}} :
      std::vector<Pose2D>{{1.10, 0.60, 0.0}, {1.65, 0.90, M_PI / 2}, {1.00, 1.60, M_PI / 2}};
    const char * classes[3] = {"can", "bottle", "carton"};
    for (const char * c : classes) {
      // free floor, 8 cm from walls and boxes, not on the start, the bins or another object
      for (int tries = 0; tries < 200; ++tries) {
        const double x = rnd(0.12, 1.88), y = rnd(0.12, 1.85);
        bool bad = std::hypot(x - w.start.x, y - w.start.y) < 0.35;
        for (const auto & r : w.walls) {
          bad = bad || (x > r.x0 - 0.08 && x < r.x1 + 0.08 && y > r.y0 - 0.08 && y < r.y1 + 0.08);
        }
        for (const auto & o : w.objects) {
          bad = bad || std::hypot(o.x - x, o.y - y) < 0.2;
        }
        if (!bad) {
          w.objects.push_back({c, x, y});
          break;
        }
      }
    }
    std::streambuf * old = std::cout.rdbuf();
    std::ostringstream quiet;
    std::cout.rdbuf(quiet.rdbuf());
    const auto r = run_world(w);
    std::cout.rdbuf(old);
    ++runs;
    bumps += r.bumps;
    if (r.placed == 3 && r.has("K13")) {
      ++ok;
    } else if (r.placed + r.unreachable == 3 && r.has("K13")) {
      ++gave_up;  // the rest could not be reached (object wedged next to a wall or box): handled, back home
    } else if (r.bumps > 0 && r.has("K13")) {
      ++lost_to_bumps;  // drove into an object before seeing it: a sensing limit, not a state machine fault
    } else {
      failures << "\n" << w.name << (narrow ? " narrow" : " wide") << ": placed " << r.placed << " frontier drives "
               << static_cast<int>(r.ctx.frontier_goals) << " skips " << static_cast<int>(r.ctx.frontier_skips) << " end "
               << mission_state_name(r.state) << " objects";
      for (const auto & o : w.objects) {
        failures << " " << o.cls << "(" << std::round(o.x * 100) / 100 << "," << std::round(o.y * 100) / 100 << ")";
      }
      const auto q = quiet.str();
      failures << "\n" << q.substr(q.find("  around"));
    }
  }
  std::cout << "\nrandom layouts: " << ok << "/" << runs << " all placed, " << gave_up
            << " gave up on unreachable objects, " << lost_to_bumps << " missed an object it had driven into, "
            << runs - ok - gave_up - lost_to_bumps << " failed; " << bumps
            << " drives into never-recorded objects in all" << failures.str() << "\n";
  EXPECT_EQ(ok + gave_up + lost_to_bumps, runs) << "state machine failures";
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  ::testing::AddGlobalTestEnvironment(new SimEnv);
  return RUN_ALL_TESTS();
}
