// Coverage of the floor by the wrist camera, and frontier goals for the explore phase (docs/mission-flow.md).
//
// CoverageGrid (pure logic, unit tested): on the SLAM map, every scan step marks the floor cells the camera saw:
// inside the measured view polygon and in line of sight from the camera, cut at walls and boxes (occupied or
// unknown map cells). When an object may have moved (dropped, not found at the pick), the floor around where it may
// lie is forgotten again (forget_seen). Frontier = free map cells not seen yet that touch seen ones; clusters shorter
// than min_frontier are dropped as in explore_lite (turtlebot3_manipulation_bringup/config/explore.yaml), except
// clusters on forgotten floor: a lost object may lie in a pocket of a few cells (by a wall, behind a box), so any
// size counts there, and those clusters are chosen before all others.
// Each frontier cell is scored by what a scan from there would add:
//   cost = distance to the robot [m] - gain * unseen floor within reach [m^2] / reach [m]
// (reach = the farthest point of the view polygon).
// and the goal stands `standoff` back from it, facing the unseen floor.
// CoverageMap wraps it for planning_master: /map in, /coverage out (OccupancyGrid: walls 100, seen floor 0,
// not seen -1, so explore_lite or RViz can read it), FrontierSource for target_planner.
#pragma once

#include <optional>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"

namespace logicat_mission
{

struct CoverageParams
{
  // Floor the wrist camera sees in the observation pose, as a polygon in the camera's ground frame (x forward
  // along the camera heading, y left, origin = the point on the floor under the camera) [m]. Measured 2026-12-04
  // on the robot (team): camera 0.453 m above the floor, optical axis 57.6 deg down, colour 69 x 42 deg ->
  // trapezoid 0.091..0.610 m ahead, half width 0.295 near and 0.485 far; the closed jaw hides the near right
  // part (image u > 400 px, v > 250 px -> right of 8.6 deg and nearer than 0.278 m).
  std::vector<std::pair<double, double>> view{
    {0.091, 0.295}, {0.091, -0.065}, {0.278, -0.080}, {0.278, -0.365}, {0.610, -0.485}, {0.610, 0.485}};
  // Same in the pose [0, -1.0, 0.7, 0.3] (camera 0.378 m high, 27.8 deg down by FK, colour 69 x 42 deg): floor from
  // 0.33 m ahead of the camera, cut at 1.0 m (detection range while driving; measure on the robot). Jaw not measured in
  // this pose. It was the drive pose until 2026-12-04; now the carry pose (holding). Driving empty-handed the arm is in
  // the observation pose, so the views while driving pick the polygon by the arm joints (view_polygon_for).
  std::vector<std::pair<double, double>> drive_view{{0.331, 0.323}, {0.331, -0.323}, {1.0, -0.73}, {1.0, 0.73}};
  // Same in the raised look pose (arm.bin_look_pose; search.high_look_angles_deg scan steps), measured on the robot
  // with tools/measure_view_polygon.py. Empty = not known: those views mark no coverage (as before, default).
  std::vector<std::pair<double, double>> high_view;
  // Floor counts as seen only this far inside the polygon (about an object radius): an object whose centre was
  // just outside the image must not sit on "seen" floor.
  double view_margin{0.03};
  int free_below{50};            // map value [0, free_below): free floor
  int occupied_from{65};         // map value >= occupied_from: wall / box (Nav2 lethal threshold)
  double min_frontier{0.35};     // m of frontier length (robot width 0.32 m), as explore.yaml
  double gain{1.0};              // weight of frontier length in the cost
  double standoff{0.40};         // m: stand up to this far before the frontier, facing it
  // rad, 0 = off: the scan at a frontier turns joint1 this far either way, so the goal need not face the unseen floor:
  // it keeps the heading it arrives with, turned only as far as brings the unseen floor within this (user 2026-12-13:
  // as little body rotation as possible, joint1 widens the view).
  double scan_reach{0.0};
  // m per rad of body rotation (turn to the goal at the start + turn at the goal) added to a goal's cost, 0 = off.
  double turn_weight{0.0};
  double min_standoff{0.15};     // m: not closer (the view starts ~0.06 m ahead of base_link)
  // Try stand-offs from min_standoff out instead of from standoff in: the robot drives up to the frontier before it
  // scans, not stopping short in floor it has seen (user 2026-12-13: short hops between scans). Off = standoff first.
  bool standoff_near_first{false};
  double skip_radius{0.3};       // m: goals near an unreachable or visited goal are not offered again
  // rad: a visited goal (K4) blocks only goals facing within this of its heading. Looking another way from the same
  // spot shows other floor (p3_hidden 12-07: one visit facing west hid the corner to the north for good).
  double visited_turn{0.785398};
  // m: nor goals this far or farther ahead of it along its heading. The view reaches 0.61 m, so each look moves the
  // frontier only a little: the next look from deeper in (p3_hidden 12-07: 0.18 m further into the corner) is progress.
  double visited_advance{0.10};
  // Robot footprint at a goal (nav2.yaml: x -0.21..0.10, y +-0.158 about base_link) plus a margin: the goal
  // must fit facing the frontier, as /is_path_valid will check it.
  double footprint_back{0.21};
  double footprint_front{0.10};
  double footprint_half_width{0.158};
  double footprint_margin{0.02};
  double goal_seen_fraction{0.6};  // of the footprint on seen floor (the front half always)
  // m: no wall or box this close to a goal's centre. The planner refuses a goal whose centre lies within the
  // inscribed radius (footprint half width) of an obstacle even when the footprint itself fits (p3_hidden 12-07: the
  // only goal at the corner, 0.16 m from a wall, was refused and skipped as unreachable).
  double goal_clearance{0.178};
};

// Which view polygon fits the arm now (joint1..joint4 [rad]): Observe in the observation pose, Drive in the pose
// drive_view was made for, None between poses (the arm is moving) or without joint values. joint1 is not compared:
// the camera heading comes from the TF.
// High: the raised look pose (CoverageParams::high_view); never picked by view_polygon_for (only scan steps use it).
enum class ViewPolygon : uint8_t {Observe, Drive, High, None};
ViewPolygon view_polygon_for(
  const std::vector<double> & joints, const std::vector<double> & observe_pose,
  const std::vector<double> & drive_view_pose, double tolerance);

// Floor forgotten because a lost object may lie there (CoverageGrid::forget_seen), in map coordinates.
struct ForgottenArea
{
  double x{0.0};
  double y{0.0};
  double radius{0.0};
  int32_t object_id{-1};
};

class CoverageGrid
{
public:
  explicit CoverageGrid(CoverageParams p = CoverageParams()) : p_(p) {}

  // New SLAM map. Seen cells are kept across map updates (moved by world position when the map grows).
  void set_map(const nav_msgs::msg::OccupancyGrid & map);
  bool has_map() const {return !map_.data.empty();}

  // One camera view: camera position and heading on the map floor.
  void mark_view(double x, double y, double heading, bool drive = false)
  {
    mark_view(x, y, heading, drive ? ViewPolygon::Drive : ViewPolygon::Observe);
  }
  void mark_view(double x, double y, double heading, ViewPolygon poly);
  // Unseen free floor [m^2] a view (observe polygon, or `poly`) from here would show (mark_view without marking).
  double unseen_in_view(double x, double y, double heading, ViewPolygon poly = ViewPolygon::Observe) const;
  bool has_view(ViewPolygon poly) const {return polygon(poly).size() >= 3;}
  // The robot stands here (scan pose): its footprint counts as seen.
  void mark_footprint(const Pose2D & robot);
  // A lost object may lie within this circle (map frame): its floor counts as not seen again. Only the camera
  // coverage changes; the SLAM map is not touched, so walls and boxes stay 100 in to_msg(). The area is kept in map
  // coordinates (also across map updates) until the object is recorded again (object_found). Visited goals (K4)
  // from which this floor could be looked at are offered again (within radius + standoff + skip_radius of the
  // centre); unreachable goals (P4) stay out.
  void forget_seen(double x, double y, double radius, int32_t object_id = -1);
  // Only the seen marks in the circle, nothing remembered (an undecided edge candidate stays unseen, 2026-12-13)
  void unmark_seen(double x, double y, double radius);
  void object_found(int32_t object_id);
  const std::vector<ForgottenArea> & forgotten() const {return forgotten_;}
  // Next frontier goal (stand-off pose facing the frontier), or nothing. Goals for forgotten floor come first.
  std::optional<Pose2D> next_frontier(const Pose2D & robot) const;
  void skip(const Pose2D & goal, FrontierSkip why = FrontierSkip::Unreachable);
  size_t skipped(FrontierSkip why) const
  {
    return why == FrontierSkip::Visited ? visited_.size() : unreachable_.size();
  }
  // A* on the map for the robot centre: cells at least `inflation` from walls, boxes and unknown cells, relaxed
  // within `goal_radius` of the goal (the goal stands right at an object or a bin). Empty if no path.
  std::vector<std::pair<double, double>> static_path(
    const Pose2D & from, const Pose2D & to, double inflation = 0.158, double goal_radius = 0.30) const;

  // The footprint (plus margin) at this pose lies inside the map and on no wall or box (map value >= occupied_from).
  // Unknown cells pass: the robot stood or drove there (cells under it are often unknown to the LiDAR). True
  // without a map (Nav2's own straight-move check still runs). Straight moves before a turn (turn_clearance.hpp).
  bool footprint_clear(const Pose2D & pose, double margin = 0.0) const;
  // Point in the camera ground frame inside the view polygon (with the margin).
  bool view_contains(double f, double l) const {return in_view(f, l, ViewPolygon::Observe);}
  // Map point (px, py) inside the view of a camera at (x, y, heading) at least `margin` inside the polygon (on top of
  // view_margin), within max_range of the camera and not behind a wall, box or unknown cell: an object there must
  // show up in the image (TargetPlanner::check_unseen).
  bool visible(double x, double y, double heading, bool drive, double px, double py, double margin,
    double max_range) const
  {
    return visible(x, y, heading, drive ? ViewPolygon::Drive : ViewPolygon::Observe, px, py, margin, max_range);
  }
  bool visible(double x, double y, double heading, ViewPolygon poly, double px, double py, double margin,
    double max_range) const;
  // A frontier goal could stand here (fits: footprint on free floor, seen enough, centre clear of walls).
  bool goal_fits(const Pose2D & g) const {return fits(g.x, g.y, g.yaw);}
  // walls 100, seen floor 0, not seen -1
  nav_msgs::msg::OccupancyGrid to_msg() const;
  size_t seen_cells() const;
  // Free map floor at (x, y) not seen yet (walls and cells off the map: false).
  bool unseen_floor(double x, double y) const
  {
    int cx, cy;
    return has_map() && cell(x, y, cx, cy) && value(cx, cy) < p_.occupied_from && !seen(cx, cy);
  }

private:
  bool cell(double x, double y, int & cx, int & cy) const;
  std::pair<double, double> unseen_around(int cx, int cy) const;
  bool fits(double x, double y, double yaw) const;
  // camera ground frame
  bool in_view(double f, double l, ViewPolygon poly, double extra_margin = 0.0) const;
  const std::vector<std::pair<double, double>> & polygon(ViewPolygon poly) const
  {
    return poly == ViewPolygon::Drive ? p_.drive_view : poly == ViewPolygon::High ? p_.high_view : p_.view;
  }
  static double reach_of(const std::vector<std::pair<double, double>> & v);
  bool line_of_sight(double x0, double y0, double x1, double y1) const;
  double reach() const;
  int value(int cx, int cy) const {return map_.data[cy * width() + cx];}
  bool free(int cx, int cy) const;
  bool seen(int cx, int cy) const {return seen_[cy * width() + cx] != 0;}
  int width() const {return static_cast<int>(map_.info.width);}
  int height() const {return static_cast<int>(map_.info.height);}
  double wx(int cx) const {return map_.info.origin.position.x + (cx + 0.5) * map_.info.resolution;}
  double wy(int cy) const {return map_.info.origin.position.y + (cy + 0.5) * map_.info.resolution;}

  CoverageParams p_;
  nav_msgs::msg::OccupancyGrid map_;
  std::vector<uint8_t> seen_;
  const ForgottenArea * forgotten_area_at(int cx, int cy) const;   // within one cell of a forgotten circle

  std::vector<Pose2D> unreachable_;   // P4
  std::vector<Pose2D> visited_;       // K4
  std::vector<ForgottenArea> forgotten_;
};

class CoverageMap : public FrontierSource
{
public:
  CoverageMap(rclcpp::Node & node, RobotState & robot);

  // planning_master hands over /map (it owns the subscription) and publishes coverage_msg() (it owns the publisher).
  void on_map(const nav_msgs::msg::OccupancyGrid & m) {grid_.set_map(m);}
  bool has_map() const {return grid_.has_map();}
  nav_msgs::msg::OccupancyGrid coverage_msg() const {return grid_.to_msg();}
  const std::string & map_topic() const {return map_topic_;}
  const std::string & topic() const {return topic_;}

  // Called by search for every scan step with a valid floor plane.
  void add_view(const geometry_msgs::msg::TransformStamped & map_from_camera, bool drive = false);

  std::optional<Pose2D> next_frontier(const Pose2D & robot) const override {return grid_.next_frontier(robot);}
  std::vector<std::pair<double, double>> path_without_objects(const Pose2D & a, const Pose2D & b) const override
  {
    return grid_.static_path(a, b);
  }
  void skip(const Pose2D & goal, FrontierSkip why) override;
  bool footprint_clear(const Pose2D & pose) const {return grid_.footprint_clear(pose, footprint_margin_);}
  void mark_footprint(const Pose2D & robot) {grid_.mark_footprint(robot);}
  double unseen_in_view(double x, double y, double heading, ViewPolygon poly = ViewPolygon::Observe) const
  {
    return grid_.unseen_in_view(x, y, heading, poly);
  }
  bool has_view(ViewPolygon poly) const {return grid_.has_view(poly);}
  void add_view(const geometry_msgs::msg::TransformStamped & map_from_camera, ViewPolygon poly);
  bool unseen_floor(double x, double y) const {return grid_.unseen_floor(x, y);}
  void unmark_seen(double x, double y, double radius) {grid_.unmark_seen(x, y, radius);}
  void forget_seen(double x, double y, double radius, int32_t object_id) override;
  void object_found(int32_t object_id) override {grid_.object_found(object_id);}
  bool visible_now(double px, double py, double margin, double max_range, double & cam_x, double & cam_y) const
  override;
  void clear_view() {last_view_.reset();}   // this view's polygon is unknown (arm moving): no check_unseen on it
  // Polygon for a view taken while driving, from the arm joints (coverage.drive_view_pose, coverage.pose_tolerance).
  ViewPolygon drive_polygon(const std::vector<double> & joints, const std::vector<double> & observe_pose) const
  {
    return view_polygon_for(joints, observe_pose, drive_view_pose_, pose_tolerance_);
  }

private:
  rclcpp::Node & node_;
  RobotState & robot_;
  CoverageGrid grid_;
  struct LastView {double x, y, heading; ViewPolygon poly;};
  std::optional<LastView> last_view_;   // add_view: the camera of the last view (check_unseen)
  double footprint_margin_{0.01};   // coverage.clear_margin: straight moves before a turn
  std::vector<double> drive_view_pose_{0.0, -1.0, 0.7, 0.3};  // the pose CoverageParams::drive_view was made for
  double pose_tolerance_{0.05};     // rad per joint (joint2..joint4) to count as in a pose
  std::string map_topic_{"/map"};
  std::string topic_{"/coverage"};
};

}  // namespace logicat_mission
