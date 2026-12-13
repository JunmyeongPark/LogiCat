// planning_master: runs the mission state machine, owns the modules, turns ROS inputs and module results into
// events (docs/state-machine-design.md 1, 9.2). Publishes /mission/state and /mission/events.
// Master rule (2026-12-09 plan 2): this node owns every subscription, publisher, action client and timer of the
// planning block. Callbacks only store what arrived; the tick hands it to the modules (PlanningIO) and runs them.
#pragma once

#include <deque>
#include <map>
#include <vector>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "logicat_interfaces/msg/arm_status.hpp"
#include "logicat_interfaces/msg/floor_object_array.hpp"
#include "logicat_interfaces/msg/mission_event.hpp"
#include "logicat_interfaces/msg/recycle_bin_array.hpp"
#include "logicat_interfaces/msg/track_status.hpp"
#include "logicat_mission/planning/obstacle_grid.hpp"
#include "logicat_mission/planning/planning_io.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "logicat_mission/planning/coverage.hpp"
#include "logicat_mission/planning/path_planner.hpp"
#include "logicat_mission/planning/path_tracker.hpp"
#include "logicat_mission/planning/robot_state.hpp"
#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/planning/turn_clearance.hpp"
#include "logicat_mission/state/mission_state_machine.hpp"
#include "logicat_mission/tasks/arm_motion.hpp"
#include "logicat_mission/tasks/pick.hpp"
#include "logicat_mission/tasks/place.hpp"
#include "logicat_mission/tasks/search.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace logicat_mission
{

// Time limits per state (docs 9.4), measured from the request (rule 9.2.2-6). 0 = no limit: the 2026-12-09 plan
// sets no timeouts for now, so every default is 0 (config/mission.yaml keeps the old values as comments).
struct Timeouts
{
  double search{0.0};
  double plan{0.0};
  double unstick{0.0};
  double track_min{0.0};     // track: max(track_min, track_factor * path length / track_speed), 0 = off
  double track_factor{0.0};
  double track_speed{0.08};
  double retreat{0.0};
  double pick{0.0};
  double place{0.0};
  double recovery{0.0};
  double turn{0.0};
  double clear_move{0.0};
};

class PlanningMaster : public rclcpp::Node, public PlanningIO
{
public:
  explicit PlanningMaster(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // PlanningIO (used by the modules, always from the tick)
  rclcpp::Time now() const override {return get_clock()->now();}
  uint64_t after(double seconds, std::function<void()> fn) override;
  void cancel_after(uint64_t token) override;
  void send_track(const logicat_interfaces::msg::TrackGoal & g) override;
  void send_arm(const logicat_interfaces::msg::ArmGoal & g) override;
  uint64_t detect(const Detect::Goal & g, DetectDone done, ErrorFn error) override;
  void cancel_detect(uint64_t token) override;

private:
  void post(const Event & e);   // thread-safe, from module callbacks
  void tick();                  // inputs to modules, timers, events, state machine
  void take_inputs();           // stored messages -> robot state, grid, coverage, path_tracker, arm_motion
  void update_grid();           // camera layer from the recorded objects, combine and pad
  void defer(std::function<void()> fn);   // from ROS callbacks: run in the next tick
  bool free_at(const Pose2D & p) const;   // footprint on map + LiDAR layers (turn_clearance moves)
  void apply(const Transition & t);
  void enter(const Transition & t);   // entry actions of 9.2.3
  void start_recovery(uint64_t request_id);
  // PATH_PLANNING entry: no recorded floor object within the turning circle before the plan (turn_clearance.hpp).
  // Drives straight first and then runs `next`, or asks the state machine to put the held object down (X4).
  // Issue #29: before the base moves (PATH_PLANNING: room to turn, unstick, then tracking) the arm has to be in its
  // travel pose (carry when holding, else drive); after a failed pick it stays above the object otherwise.
  void arm_to_travel_pose(uint64_t id, std::function<void()> next);
  double arm_travel_tolerance_{0.10};   // rad, any joint farther from the travel pose: move the arm first
  bool precise_bin_view_{false};        // path_tracker.precise_bin_view: bin-front views end like an approach (issue #28)
  void make_room_to_turn(uint64_t request_id, std::function<void()> next);
  // The plan was refused at its start (the first turn sweeps a wall or a box where the robot stands): drive straight
  // to where it can turn and plan the same goal again (turn_room_on_map). False: pass the result on as it is.
  bool room_to_turn_on_map(uint64_t request_id);
  // The plan to an object or a bin was refused farther along than its start (z11: a short path bends in a pocket):
  // check a straight approach once instead (turn_clearance.hpp straight_approach). False: pass the result on.
  bool straight_approach_instead(uint64_t request_id);
  // PLACE entry for a put-down behind (X1, X4): back up if the turn needs room, turn around, put it down.
  void put_down_behind(uint64_t request_id);
  void arm_deadline(Module m, double seconds);
  void check_deadline();
  void watch_grip();
  void watch_bin_tag();  // K15: the bin being driven to got its tag read on the way
  void cancel_all();
  // A behaviour without a transition row of its own (straight move before replanning, goal moved for the turn, ...):
  // logs the text and puts it on /mission/events with from_state == to_state and the reason "act/<key>: <text>",
  // so tools count it by key instead of by the log text (tools/dev/mission_dashboard.py BEHAVIOURS).
  void report_action(const char * key, bool warn, const char * format, ...) __attribute__((format(printf, 4, 5)));
  std::string state_line() const;
  void publish_state(bool force);
  // /mission/objects and /mission/bins (team request 2026-12-10): the target planner's lists, sent when they change.
  void publish_lists(bool force);

  ObstacleGrid grid_;
  std::unique_ptr<RobotState> robot_;
  std::unique_ptr<TargetPlanner> targets_;
  std::unique_ptr<CoverageMap> coverage_;
  std::unique_ptr<MissionStateMachine> sm_;
  std::unique_ptr<ArmMotion> arm_;
  std::unique_ptr<PathPlanner> planner_;
  std::unique_ptr<PathTracker> tracker_;
  std::unique_ptr<Search> search_;
  std::unique_ptr<Pick> pick_;
  std::unique_ptr<Place> place_;
  Timeouts timeouts_;
  bool turn_clearance_on_{true};
  bool turn_only_in_padding_{true};   // turn_clearance.only_in_padding
  TurnClearanceParams turn_params_;
  std::optional<Pose2D> clear_failed_at_;   // a straight move failed from here: not tried again from this pose
  double start_collision_{0.30};           // m along the path: a collision this close is the first turn
  std::function<void()> replan_;           // the current PATH_PLANNING request's plan, for room_to_turn_on_map
  uint64_t map_room_request_{0};           // request the moves below were made for
  int map_room_moves_{0};
  double rotate_back_out() const;                  // at most two per request
  // place.back_out_extra (m, < 0 = off): after placing at a bin, the next plan first backs straight out by the drive-in
  // distance + this, then turns (user 2026-12-13: it turned at the bin-front waypoint and hit the bin)
  double place_back_out_extra_{-1.0};
  double pending_bin_back_{0.0};
  int put_down_after_failures_{0};
  int carry_plan_failures_{0};
  bool may_put_down_now() const;
  bool frontier_precise_{true};   // target_planner.frontier_precise: frontier goals end with the precise approach
  bool home_precise_{false};   // target_planner.home_precise: the return to the start ends with the precise approach
  std::optional<std::vector<Pose2D>> reverse_to_rotate_free() const;   // came_in_ backward until it can turn
  // The turn the path needs at `at` (A* to turn_goal_: heading of the path turn_look m out) sweeps the real footprint
  // (rectangle, every 5 deg) off walls, LiDAR cells and recorded objects. The rotate padding (a circle around the
  // farthest corner) is only the shortcut "any turn is free" (user 2026-12-13: it backed up far too often).
  bool can_turn_here(const Pose2D & at) const;
  bool turn_free_at(const Pose2D & at) const
  {
    return grid_.rotate_free(at.x, at.y) || can_turn_here(at);
  }
  std::optional<Pose2D> turn_goal_;   // goal of the current PATH_PLANNING (can_turn_here)
  std::vector<Pose2D> reverse_further() const;   // came_in_ backward up to max_backward (P11)
  double straight_back_further() const;          // no came_in_: straight back up to max_backward (P11)
  nav_msgs::msg::Path to_path(const std::vector<Pose2D> & poses);   // map frame, stamped now
  bool bin_front_tag_only_{false};          // search.bin_front_tag_only
  std::vector<Pose2D> came_in_;            // last path driven (forward headings), to back out along (reverse_out)
  uint64_t straight_request_{0};           // request a straight approach was tried for (once each)
  double straight_max_length_{0.8};        // m, turn_clearance.straight_approach_max (0 = off)
  double grip_lost_time_{0.5};

  std::mutex queue_mutex_;
  std::deque<Event> queue_;
  uint8_t hw_state_{HwState::IDLE};
  bool hw_seen_{false};
  uint8_t fault_in_{MissionState::WAIT};   // state the last FAULT came from (state line "in:")
  rclcpp::Time last_state_pub_;
  uint8_t last_published_state_{255};

  // The one running time limit
  bool deadline_armed_{false};
  rclcpp::Time deadline_;
  Module deadline_module_{Module::None};
  uint64_t deadline_request_{0};

  rclcpp::Time grip_empty_since_;
  bool grip_lost_sent_{false};
  uint64_t bin_seen_sent_{0};  // request id the TargetSeen event was sent for
  // path_tracker.two_step_approach: lying objects are approached path -> (heading checked) -> STRAIGHT (standing
  // ones and false: one path)
  bool two_step_approach_{false};
  // grid.target_lidar_ignore: LiDAR cells this close to the target object are no obstacle to its approach [m]
  double target_lidar_ignore_{0.0};
  bool show_ignored_{false};   // grid.show_ignored: /planning_grid draws the ignored target padding as 99
  // search.pick_on_sight: an object recorded (class decided) while driving to a frontier stops the drive and is picked
  // (K16); the frontier scan itself stops early too (Search). user 2026-12-13
  bool pick_on_sight_{false};
  // target_planner.bin_lidar_fit: bin centres follow the bin fronts the LiDAR keeps seeing (front + half depth along the
  // facing direction, centre across), and so do their bin-front stops / place waypoints. user 2026-12-13
  bool bin_lidar_fit_{false};
  double bin_half_depth_{0.13};
  void fit_bins_to_lidar();
  // search.lidar_blob_look: a small LiDAR blob (not on the map, no recorded object there) is a standing object the
  // camera has not recorded: its floor is forgotten in the coverage once, so exploration goes to look at it first
  bool blob_look_{false};
  double blob_max_size_{0.12};
  std::vector<std::pair<double, double>> blobs_looked_;
  void look_at_lidar_blobs();
  // search.edge_candidates: objects cut by the image border far away. Their floor is forgotten (exploration goes
  // there); a scan that ends within edge_check_range of one and records nothing near it marks an empty area of
  // edge_empty_radius there, never visited for it again (user 2026-12-13).
  struct EdgeCandidate {double x, y; uint64_t after_scan; bool viewed{false};};
  // search.edge_need_view: a candidate is decided only by a scan whose valid view (floor plane trusted) had it inside
  // with edge_view_margin to spare; until then its circle stays unseen (user 2026-12-13: a bin tag look 0.62 m away
  // "decided" a bottle it never looked at). Off = the old rule (any scan within edge_check_range).
  bool edge_need_view_{false};
  double edge_view_margin_{0.08};
  double edge_view_range_{1.2};
  void mark_edge_viewed();
  std::vector<EdgeCandidate> edge_pending_;
  uint64_t edge_scans_seen_{0};
  double edge_check_range_{0.7};
  double edge_empty_radius_{0.15};
  double edge_forget_radius_ = 0.25;   // floor marked unseen around a far partial (2026-12-13: object size)
  double blob_forget_radius_ = 0.20;   // the same around an unexplained LiDAR blob
  void check_edge_candidates();
  // search.drive_relook: driving (not carrying, not retreating), an object cut by the image border in a drive view ->
  // stop, look again with the arm only (one stopped step), then replan from here (K14); at most once per drive request
  // and drive_relook_cooldown s apart (user 2026-12-13)
  bool drive_relook_on_{false};
  double drive_relook_cooldown_{5.0};
  bool relooking_{false};
  uint64_t relook_request_{0};
  rclcpp::Time last_relook_{0, 0, RCL_ROS_TIME};
  // pick.correct_in_place: a pick check that finds the object just out of reach (NotInReach, within
  // correct_max_offset of the reach point) turns toward it on the spot and drives straight to reach_x, then checks again
  // (at most correct_max per object) instead of planning the approach again (user 2026-12-13)
  bool correct_in_place(uint64_t id);
  int pick_correct_max_{0};
  double pick_correct_max_offset_{0.15};
  double pick_correct_back_{0.0};   // pick.correct_back [m]: back off this far before the correction turn (0 = turn here)
  // pick.pick_after_correct: after that correction pick right away at the corrected position, without a new pick
  // check (user 2026-12-13: the second check found it out of range again, 0.128 m, and corrected once more)
  bool pick_after_correct_{false};
  // The one blind pick (pick.always_try) failed: the recorded long axis was wrong. Straight back pick.blind_back [m]
  // and run the pick check again (fresh axis, or C3 when nothing is there) (user 2026-12-13 16:1x).
  bool recheck_after_blind(uint64_t id);
  double pick_blind_back_{0.10};
  // grip.open_for_travel: not holding and the gripper below open_for_travel_below [m] -> GRIP open before driving
  bool open_for_travel_{false};
  double open_for_travel_from_{0.015};
  // grid.carry_seen_only: while carrying (task Bin) the path keeps to floor the camera has seen (plus
  // carry_seen_margin): an unexplored spot may hide an object (user 2026-12-13). No such path: planned once more
  // without it (that request only).
  bool carry_seen_only_{false};
  double carry_seen_margin_{0.05};
  // grid.carry_seen_fallback: no path over seen floor -> plan once more over all of it (false: never, user 2026-12-13:
  // carrying stays on explored floor only)
  bool carry_seen_fallback_{true};
  // grid.mark_driven: the footprint the robot drives over is recorded (ObstacleGrid driven layer) and counted as
  // seen floor. grid.carry_driven_fallback: carrying, no path over seen floor -> plan once more on the driven cells only
  // (the way it went: start, every bin front and every place since are joined by it). user 2026-12-13
  bool mark_driven_{false};
  bool carry_driven_fallback_{false};
  uint64_t carry_driven_id_{0};
  std::optional<Pose2D> last_driven_;
  void record_driven();
  uint64_t carry_seen_off_id_{0};
  bool carry_seen_active() const;
  double pick_reach_x_{0.16};
  std::map<int32_t, int> pick_corrections_;

  // Inputs stored by the callbacks (master rule), taken over in the tick.
  std::mutex in_mutex_;
  nav_msgs::msg::Odometry::ConstSharedPtr in_odom_;
  rclcpp::Time in_odom_time_;
  sensor_msgs::msg::JointState::ConstSharedPtr in_joints_;
  std::deque<sensor_msgs::msg::LaserScan::ConstSharedPtr> in_scans_;
  nav_msgs::msg::OccupancyGrid::ConstSharedPtr in_map_;
  std::vector<logicat_interfaces::msg::TrackStatus> in_track_;
  std::vector<logicat_interfaces::msg::ArmStatus> in_arm_;
  std::optional<std::pair<double, double>> in_cmd_vel_;
  rclcpp::Time in_cmd_vel_time_;
  std::deque<std::function<void()>> deferred_;
  // after()
  uint64_t next_timer_token_{0};
  std::map<uint64_t, std::pair<rclcpp::Time, std::function<void()>>> timers_;
  // detect()
  std::unique_ptr<ActionCall<Detect>> detect_call_;
  uint64_t detect_token_{0};
  uint64_t detect_owner_{0};
  double detect_timeout_{5.0};
  double target_keepout_{0.03};   // path_planner.target_keepout [m] on top of the drive padding (object radius)   // perception.detect_timeout [s], 0 = wait for ever
  void send_detect(uint64_t token, const Detect::Goal & g, DetectDone done, ErrorFn error);
  uint64_t drive_detect_token_{0};
  double drive_detect_period_{1.0};
  rclcpp::Time last_drive_detect_;
  rclcpp::Time last_publish_;

  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::SubscriptionBase::SharedPtr odom_sub_;
  rclcpp::SubscriptionBase::SharedPtr joint_sub_;
  rclcpp::SubscriptionBase::SharedPtr scan_sub_;
  rclcpp::SubscriptionBase::SharedPtr map_sub_;
  rclcpp::SubscriptionBase::SharedPtr track_status_sub_;
  rclcpp::SubscriptionBase::SharedPtr arm_status_sub_;
  rclcpp::SubscriptionBase::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<logicat_interfaces::msg::TrackGoal>::SharedPtr track_pub_;
  rclcpp::Publisher<logicat_interfaces::msg::ArmGoal>::SharedPtr arm_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr coverage_pub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Subscription<HwState>::SharedPtr hw_sub_;
  rclcpp::Publisher<MissionState>::SharedPtr state_pub_;
  rclcpp::Publisher<logicat_interfaces::msg::MissionEvent>::SharedPtr event_pub_;
  rclcpp::Publisher<logicat_interfaces::msg::FloorObjectArray>::SharedPtr objects_pub_;
  rclcpp::Publisher<logicat_interfaces::msg::RecycleBinArray>::SharedPtr bins_pub_;
  logicat_interfaces::msg::FloorObjectArray last_objects_;   // as last sent, header stamp zeroed (change check)
  logicat_interfaces::msg::RecycleBinArray last_bins_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  // Detection while driving (docs/mission-flow.md): Detect at drive_detect_rate in PATH_TRACKING (NORMAL mode),
  // results registered like a scan step in the drive pose.
  void drive_detect();
  bool drive_detect_busy_{false};
};

}  // namespace logicat_mission
