// Hardware (upper) state machine IDLE / RUN / FAULT. docs/state-machine-design.md section 2 and 9.3 (H1-H7).
// Runs on the Pi so that safety does not depend on Wi-Fi.
//
// Monitors (parameters in config/mission.yaml, node `hardware_state_machine`):
//   watch        "name:type" topics; silent longer than watch_timeout -> H05
//   battery      median of /battery_state over `window` s below fault_v -> H04 (below warn_v: warning)
//   controllers  required controllers not "active" -> H05. Topics of the drive controller (controllers.drive_topics,
//                e.g. /odom) are ignored while it is deactivated (FAULT, reset check) and get a fresh timer on reset.
//   localization map -> odom older than max_age, or ahead of now by more than max_future -> H06 (start and RUN)
//   camera       wrist camera topic silent while the mission is in SEARCH/PICK/PLACE -> H03 (RUN)
//   estop        any message on estop_topic -> H07, latched until /hw/reset
//   mission      /mission/state FAULT with recoverable == false -> its code (RUN)
// A monitor that never produced data is "not ready": it blocks /hw/start but is not a fault, so this node may
// start before the bringup. FAULT cancels Nav2 and arm goals, deactivates the drive controller (halts the wheels),
// keeps the arm torque on, and latches until /hw/reset.
//
// /mission/events (machine = MACHINE_HARDWARE): the reason starts with the row ID, "H1: /hw/start". The refused rows
// H2 and H7 are events too, with from_state == to_state. HwState.warnings carries what would block /hw/start (IDLE)
// or /hw/reset (FAULT) as "not ready: <item>" (kNotReadyPrefix): monitors without data yet and, in IDLE, the
// start-only checks (map -> odom, camera, mission) that fail.
#pragma once

#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "action_msgs/srv/cancel_goal.hpp"
#include "controller_manager_msgs/srv/list_controllers.hpp"
#include "controller_manager_msgs/srv/switch_controller.hpp"
#include "logicat_interfaces/msg/mission_event.hpp"
#include "logicat_mission/state/mission_types.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace logicat_mission
{

// HwState.warnings entries that say what blocks /hw/start or /hw/reset start with this.
inline constexpr const char * kNotReadyPrefix = "not ready: ";

// Row of an entry into FAULT (docs/state-machine-design.md 9.3): H5 when every fault comes from the mission
// (recoverable == false, detail "mission unrecoverable: ..."), else H4 (a monitor, also the emergency stop).
std::string fault_row(const std::vector<FaultCode> & faults);

class HardwareStateMachine : public rclcpp::Node
{
public:
  explicit HardwareStateMachine(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  uint8_t state();

private:
  struct Watch
  {
    std::string topic;
    std::string type;
    double timeout{0.5};
    std::string code;
    bool drive_topic{false};  // published by the drive controller, silent while it is deactivated in FAULT
    bool seen{false};
    rclcpp::Time last;
    rclcpp::GenericSubscription::SharedPtr sub;
  };

  // One evaluation of all monitors.
  struct Check
  {
    std::vector<FaultCode> faults;       // violations of monitors that were working
    std::vector<std::string> not_ready;  // monitors that never produced data
    std::vector<std::string> warnings;
  };

  size_t add_watch(const std::string & topic, const std::string & type, double timeout, const std::string & code);
  void request_controller_list();
  // for_run adds the start/RUN-only monitors (localization, camera, mission); skip_drive ignores the drive
  // controller, which is deactivated on purpose while in FAULT.
  Check evaluate(bool for_run, bool skip_drive);
  double battery_median() const;
  void tick();
  void add_fault(const FaultCode & f);
  void enter_fault(const std::vector<FaultCode> & faults);
  void on_start(std_srvs::srv::Trigger::Response & r);
  void on_stop(std_srvs::srv::Trigger::Response & r);
  void on_reset(std_srvs::srv::Trigger::Response & r);
  void set_state(uint8_t s, const std::string & row, const std::string & reason);
  // H2 / H7: the request is refused, the state stays (an event with from_state == to_state).
  void refuse(const std::string & row, const std::vector<FaultCode> & faults, const std::string & message);
  std::string state_line() const;
  void publish_event(uint8_t from, const FaultCode & f, const std::string & row, const std::string & reason);
  void publish_state(bool force);
  static std::vector<std::string> describe(const std::vector<FaultCode> & faults);

  // parameters
  double rate_{10.0};
  double watch_timeout_{0.5};
  bool battery_enabled_{true};
  std::string battery_topic_;
  double battery_fault_v_{11.0}, battery_warn_v_{11.2}, battery_window_{10.0}, battery_timeout_{1.0};
  std::vector<std::string> required_controllers_;
  std::string drive_controller_;
  std::vector<std::string> drive_topics_;
  double controller_period_{1.0};
  double controller_timeout_{10.0};   // s without a controller list before H05 (Wi-Fi answers took 3-4 s)
  bool localization_enabled_{true};
  std::string loc_parent_, loc_child_;
  double loc_max_age_{0.5}, loc_max_future_{0.2};
  bool camera_enabled_{false};
  std::set<uint8_t> camera_states_;
  std::vector<std::string> cancel_actions_;

  // state, guarded by mutex_
  std::mutex mutex_;
  uint8_t state_{HwState::IDLE};
  std::vector<FaultCode> faults_;
  std::vector<std::string> warnings_;
  std::vector<Watch> watches_;
  std::optional<size_t> camera_watch_;
  std::deque<std::pair<rclcpp::Time, double>> battery_;
  std::map<std::string, std::string> controllers_;
  bool controllers_seen_{false};
  rclcpp::Time controllers_stamp_;
  bool loc_seen_{false};
  bool estop_{false};
  MissionState mission_;
  bool mission_seen_{false};
  rclcpp::Time last_state_pub_;
  uint8_t last_published_state_{255};
  size_t last_published_faults_{0};

  // ROS
  rclcpp::CallbackGroup::SharedPtr clients_;
  // Topic watch callbacks: own group so they keep stamping while /hw/reset waits for switch_controller.
  rclcpp::CallbackGroup::SharedPtr watches_group_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr estop_sub_;
  rclcpp::Subscription<MissionState>::SharedPtr mission_sub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedPtr list_client_;
  rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedPtr switch_client_;
  std::vector<rclcpp::Client<action_msgs::srv::CancelGoal>::SharedPtr> cancel_clients_;
  rclcpp::Publisher<HwState>::SharedPtr state_pub_;
  rclcpp::Publisher<logicat_interfaces::msg::MissionEvent>::SharedPtr event_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_, stop_srv_, reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_, list_timer_;
};

}  // namespace logicat_mission
