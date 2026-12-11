#include "logicat_mission/state/hardware_state_machine.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <iomanip>
#include <sstream>

#include "tf2/exceptions.hpp"

using namespace std::chrono_literals;
using logicat_interfaces::msg::MissionEvent;

namespace logicat_mission
{

namespace
{
const std::string kMissionFault = "mission unrecoverable: ";
}  // namespace

std::string fault_row(const std::vector<FaultCode> & faults)
{
  const bool mission = !faults.empty() && std::all_of(
    faults.begin(), faults.end(), [](const FaultCode & f) {return f.detail.rfind(kMissionFault, 0) == 0;});
  return mission ? "H5" : "H4";
}

HardwareStateMachine::HardwareStateMachine(const rclcpp::NodeOptions & options)
: Node("hardware_state_machine", options)
{
  rate_ = declare_parameter("rate", 10.0);
  watch_timeout_ = declare_parameter("watch_timeout", 0.5);
  battery_enabled_ = declare_parameter("battery.enabled", true);
  battery_topic_ = declare_parameter("battery.topic", std::string("/battery_state"));
  battery_fault_v_ = declare_parameter("battery.fault_v", 11.0);
  battery_warn_v_ = declare_parameter("battery.warn_v", 11.2);
  battery_window_ = declare_parameter("battery.window", 10.0);
  battery_timeout_ = declare_parameter("battery.timeout", 1.0);
  required_controllers_ = declare_parameter(
    "controllers.required", std::vector<std::string>{"diff_drive_controller", "arm_controller"});
  drive_controller_ = declare_parameter("controllers.drive", std::string("diff_drive_controller"));
  drive_topics_ = declare_parameter("controllers.drive_topics", std::vector<std::string>{"/odom"});
  controller_period_ = declare_parameter("controllers.period", 1.0);
  controller_timeout_ = declare_parameter("controllers.answer_timeout", controller_timeout_);
  const auto manager = declare_parameter("controllers.manager", std::string("/controller_manager"));
  localization_enabled_ = declare_parameter("localization.enabled", true);
  loc_parent_ = declare_parameter("localization.parent", std::string("map"));
  loc_child_ = declare_parameter("localization.child", std::string("odom"));
  loc_max_age_ = declare_parameter("localization.max_age", 0.5);
  loc_max_future_ = declare_parameter("localization.max_future", 0.2);
  camera_enabled_ = declare_parameter("camera.enabled", false);
  const auto camera_states = declare_parameter(
    "camera.mission_states",
    std::vector<int64_t>{MissionState::SEARCH, MissionState::PICK, MissionState::PLACE});
  cancel_actions_ = declare_parameter("cancel_actions", std::vector<std::string>{});
  const auto watch_list = declare_parameter(
    "watch", std::vector<std::string>{"/odom:nav_msgs/msg/Odometry", "/joint_states:sensor_msgs/msg/JointState"});
  const auto estop_topic = declare_parameter("estop_topic", std::string("/estop"));
  for (auto s : camera_states) {
    camera_states_.insert(static_cast<uint8_t>(s));
  }

  clients_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  // Without its own group a watch callback waits behind /hw/reset (up to 3 s for switch_controller): a switch
  // slower than watch_timeout then left /scan and /joint_states stale and the reset fell back to FAULT at once
  // (H05 '/scan silent 0.52 s', maze 2026-12-10). The battery and the emergency stop subscriptions use it too: a
  // switch slower than battery.timeout faulted on '/battery_state silent' the same way, and an estop is taken at once.
  watches_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions watch_options;
  watch_options.callback_group = watches_group_;

  // Topic watches. Best effort subscribes to both reliable and best effort publishers.
  for (const auto & item : watch_list) {
    const auto colon = item.find(':');
    if (colon == std::string::npos) {
      throw std::runtime_error("watch entry '" + item + "' must be name:type");
    }
    add_watch(item.substr(0, colon), item.substr(colon + 1), watch_timeout_, FaultCode::H05_DATA_LOST);
  }
  if (camera_enabled_) {
    const auto topic = declare_parameter("camera.topic", std::string("/camera/color/camera_info"));
    const auto type = declare_parameter("camera.type", std::string("sensor_msgs/msg/CameraInfo"));
    const auto timeout = declare_parameter("camera.timeout", 1.0);
    camera_watch_ = add_watch(topic, type, timeout, FaultCode::H03_CAMERA_NO_FRAMES);
  }

  if (battery_enabled_) {
    battery_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      battery_topic_, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::BatteryState::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto t = now();
        battery_.emplace_back(t, m->voltage);
        while (!battery_.empty() && (t - battery_.front().first).seconds() > battery_window_) {
          battery_.pop_front();
        }
      }, watch_options);
  }
  estop_sub_ = create_subscription<std_msgs::msg::Empty>(
    estop_topic, 10, [this](std_msgs::msg::Empty::ConstSharedPtr) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!estop_) {
        RCLCPP_WARN(get_logger(), "emergency stop received");
      }
      estop_ = true;
    }, watch_options);
  mission_sub_ = create_subscription<MissionState>(
    "/mission/state", rclcpp::QoS(1).reliable().transient_local(),
    [this](MissionState::ConstSharedPtr m) {
      std::lock_guard<std::mutex> lock(mutex_);
      mission_ = *m;
      mission_seen_ = true;
    });

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

  list_client_ = create_client<controller_manager_msgs::srv::ListControllers>(
    manager + "/list_controllers", rclcpp::ServicesQoS(), clients_);
  switch_client_ = create_client<controller_manager_msgs::srv::SwitchController>(
    manager + "/switch_controller", rclcpp::ServicesQoS(), clients_);
  for (const auto & a : cancel_actions_) {
    cancel_clients_.push_back(
      create_client<action_msgs::srv::CancelGoal>(a + "/_action/cancel_goal", rclcpp::ServicesQoS(), clients_));
  }

  state_pub_ = create_publisher<HwState>("/hw/state", rclcpp::QoS(1).reliable().transient_local());
  event_pub_ = create_publisher<MissionEvent>("/mission/events", 20);

  using Trigger = std_srvs::srv::Trigger;
  start_srv_ = create_service<Trigger>(
    "/hw/start", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {on_start(*r);});
  stop_srv_ = create_service<Trigger>(
    "/hw/stop", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {on_stop(*r);});
  reset_srv_ = create_service<Trigger>(
    "/hw/reset", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr r) {on_reset(*r);});

  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_), [this]() {tick();});
  list_timer_ = create_wall_timer(
    std::chrono::duration<double>(controller_period_), [this]() {request_controller_list();}, clients_);

  RCLCPP_INFO(
    get_logger(), "up: %zu topic watches, battery %s, localization %s, camera %s, %zu cancel targets",
    watches_.size(), battery_enabled_ ? "on" : "off", localization_enabled_ ? "on" : "off",
    camera_enabled_ ? "on" : "off", cancel_actions_.size());
  publish_state(true);
}

uint8_t HardwareStateMachine::state()
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

size_t HardwareStateMachine::add_watch(
  const std::string & topic, const std::string & type, double timeout, const std::string & code)
{
  const size_t i = watches_.size();
  Watch w;
  w.topic = topic;
  w.type = type;
  w.timeout = timeout;
  w.code = code;
  w.drive_topic = std::find(drive_topics_.begin(), drive_topics_.end(), topic) != drive_topics_.end();
  w.last = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  watches_.push_back(w);
  rclcpp::SubscriptionOptions options;
  options.callback_group = watches_group_;
  watches_[i].sub = create_generic_subscription(
    topic, type, rclcpp::SensorDataQoS(),
    [this, i](std::shared_ptr<const rclcpp::SerializedMessage>) {
      std::lock_guard<std::mutex> lock(mutex_);
      watches_[i].seen = true;
      watches_[i].last = now();
    }, options);
  return i;
}

void HardwareStateMachine::request_controller_list()
{
  if (!list_client_->service_is_ready()) {
    return;
  }
  list_client_->async_send_request(
    std::make_shared<controller_manager_msgs::srv::ListControllers::Request>(),
    [this](rclcpp::Client<controller_manager_msgs::srv::ListControllers>::SharedFuture f) {
      std::lock_guard<std::mutex> lock(mutex_);
      controllers_.clear();
      for (const auto & c : f.get()->controller) {
        controllers_[c.name] = c.state;
      }
      controllers_seen_ = true;
      controllers_stamp_ = now();
    });
}

HardwareStateMachine::Check HardwareStateMachine::evaluate(bool for_run, bool skip_drive)
{
  Check c;
  const auto t = now();
  for (size_t i = 0; i < watches_.size(); ++i) {
    const auto & w = watches_[i];
    if (camera_watch_ && i == *camera_watch_) {
      if (!for_run || !mission_seen_ || !camera_states_.count(mission_.state)) {
        continue;
      }
    }
    if (skip_drive && w.drive_topic) {
      continue;  // the drive controller is deactivated on purpose
    }
    if (!w.seen) {
      c.not_ready.push_back("no " + w.topic + " yet");
      continue;
    }
    const double age = (t - w.last).seconds();
    if (age > w.timeout) {
      std::ostringstream d;
      d << w.topic << " silent " << std::fixed << std::setprecision(2) << age << " s";
      c.faults.push_back(make_fault(w.code, d.str()));
    }
  }
  if (battery_enabled_) {
    if (battery_.empty()) {
      c.not_ready.push_back("no " + battery_topic_ + " yet");
    } else if ((t - battery_.back().first).seconds() > battery_timeout_) {
      c.faults.push_back(make_fault(FaultCode::H05_DATA_LOST, battery_topic_ + " silent"));
    } else {
      const double v = battery_median();
      std::ostringstream d;
      d << std::fixed << std::setprecision(2) << v << " V";
      if (v < battery_fault_v_) {
        c.faults.push_back(make_fault(FaultCode::H04_BATTERY_LOW, "battery " + d.str()));
      } else if (v < battery_warn_v_) {
        c.warnings.push_back("battery " + d.str() + " below warn");
      }
    }
  }
  if (!controllers_seen_) {
    c.not_ready.push_back("no controller list yet");
  } else if ((t - controllers_stamp_).seconds() > std::max(controller_timeout_, 3 * controller_period_)) {
    c.faults.push_back(make_fault(FaultCode::H05_DATA_LOST, "controller_manager not answering"));
  } else {
    for (const auto & name : required_controllers_) {
      if (skip_drive && name == drive_controller_) {
        continue;
      }
      const auto it = controllers_.find(name);
      if (it == controllers_.end() || it->second != "active") {
        c.faults.push_back(make_fault(
          FaultCode::H05_DATA_LOST, name + " " + (it == controllers_.end() ? std::string("missing") : it->second)));
      }
    }
  }
  if (estop_) {
    c.faults.push_back(make_fault(FaultCode::H07_ESTOP, "estop received"));
  }
  if (for_run && localization_enabled_) {
    try {
      const auto tf = tf_buffer_->lookupTransform(loc_parent_, loc_child_, tf2::TimePointZero);
      const double age = (t - rclcpp::Time(tf.header.stamp, t.get_clock_type())).seconds();
      loc_seen_ = true;
      std::ostringstream d;
      d << loc_parent_ << " -> " << loc_child_ << " age " << std::fixed << std::setprecision(2) << age << " s";
      if (age > loc_max_age_) {
        c.faults.push_back(make_fault(FaultCode::H06_LOCALIZATION_STALE, d.str()));
      } else if (age < -loc_max_future_) {
        c.faults.push_back(make_fault(FaultCode::H06_LOCALIZATION_STALE, d.str() + " (clock ahead)"));
      }
    } catch (const tf2::TransformException &) {
      if (loc_seen_) {
        c.faults.push_back(make_fault(FaultCode::H06_LOCALIZATION_STALE, loc_parent_ + " -> " + loc_child_ + " lost"));
      } else {
        c.not_ready.push_back("no " + loc_parent_ + " -> " + loc_child_ + " yet");
      }
    }
  }
  if (for_run && mission_seen_ && mission_.state == MissionState::FAULT && !mission_.recoverable &&
    !mission_.fault.code.empty())
  {
    c.faults.push_back(make_fault(mission_.fault.code, kMissionFault + mission_.fault.detail));
  }
  return c;
}

double HardwareStateMachine::battery_median() const
{
  std::vector<double> v;
  v.reserve(battery_.size());
  for (const auto & s : battery_) {
    v.push_back(s.second);
  }
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

std::vector<std::string> HardwareStateMachine::describe(const std::vector<FaultCode> & faults)
{
  std::vector<std::string> out;
  for (const auto & f : faults) {
    out.push_back(f.code + " " + f.detail);
  }
  return out;
}

void HardwareStateMachine::tick()
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto c = evaluate(state_ == HwState::RUN, state_ == HwState::FAULT);
  warnings_ = c.warnings;
  // What /hw/start (IDLE) or /hw/reset (FAULT, the same check as above) would refuse for, besides faults:
  // monitors without data yet and, in IDLE, the start-only checks. Shown so the H1-H7 check sees it before H2.
  auto blocked = c.not_ready;
  if (state_ == HwState::IDLE) {
    const auto start = evaluate(true, false);
    blocked = start.not_ready;
    for (const auto & f : start.faults) {
      const bool idle_fault = std::any_of(
        c.faults.begin(), c.faults.end(),
        [&f](const FaultCode & g) {return g.code == f.code && g.detail == f.detail;});
      if (!idle_fault) {
        blocked.push_back(f.code + " " + f.detail);
      }
    }
  }
  for (const auto & b : blocked) {
    warnings_.push_back(kNotReadyPrefix + b);
  }
  if (state_ != HwState::FAULT && !c.faults.empty()) {
    enter_fault(c.faults);  // H4 (monitor violation in IDLE/RUN), H5 (mission unrecoverable in RUN)
  } else if (state_ == HwState::FAULT) {
    for (const auto & f : c.faults) {  // keep collecting while latched
      add_fault(f);
    }
  }
  publish_state(false);
}

void HardwareStateMachine::add_fault(const FaultCode & f)
{
  const auto source = [](const std::string & d) {return d.substr(0, d.find(' '));};
  for (const auto & g : faults_) {
    if (g.code == f.code && source(g.detail) == source(f.detail)) {
      return;  // same code from the same source already latched
    }
  }
  faults_.push_back(f);
}

void HardwareStateMachine::enter_fault(const std::vector<FaultCode> & faults)
{
  for (const auto & f : faults) {
    add_fault(f);
  }
  const auto from = state_;
  state_ = HwState::FAULT;
  // Cancel every goal of the configured action servers (zero goal id and stamp = all goals).
  for (auto & client : cancel_clients_) {
    if (client->service_is_ready()) {
      client->async_send_request(std::make_shared<action_msgs::srv::CancelGoal::Request>());
    }
  }
  // Deactivating the diff drive controller halts the wheels; the arm controllers keep holding.
  if (switch_client_->service_is_ready()) {
    auto req = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
    req->deactivate_controllers = {drive_controller_};
    req->strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
    req->timeout = rclcpp::Duration(2s);
    switch_client_->async_send_request(
      req, [this](rclcpp::Client<controller_manager_msgs::srv::SwitchController>::SharedFuture f) {
        if (!f.get()->ok) {
          RCLCPP_ERROR(
            get_logger(), "could not deactivate %s: %s", drive_controller_.c_str(), f.get()->message.c_str());
        }
      });
  } else {
    RCLCPP_ERROR(get_logger(), "switch_controller service not available, wheels not stopped by this node");
  }
  RCLCPP_ERROR(get_logger(), "%s -> FAULT: %s", hw_state_name(from), join(describe(faults_)).c_str());
  publish_event(from, faults.front(), fault_row(faults), "monitor: " + join(describe(faults)));
  publish_state(true);
}

void HardwareStateMachine::on_start(std_srvs::srv::Trigger::Response & r)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != HwState::IDLE) {
    r.success = false;
    r.message = std::string("not IDLE (") + hw_state_name(state_) + ")";
    return;
  }
  auto c = evaluate(true, false);
  if (!c.faults.empty() || !c.not_ready.empty()) {  // H2
    auto reasons = describe(c.faults);
    reasons.insert(reasons.end(), c.not_ready.begin(), c.not_ready.end());
    r.success = false;
    r.message = "start refused: " + join(reasons);
    refuse("H2", c.faults, r.message);
    return;
  }
  set_state(HwState::RUN, "H1", "/hw/start");
  r.success = true;
  r.message = "RUN";
}

void HardwareStateMachine::on_stop(std_srvs::srv::Trigger::Response & r)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ != HwState::RUN) {
    r.success = false;
    r.message = std::string("not RUN (") + hw_state_name(state_) + ")";
    return;
  }
  set_state(HwState::IDLE, "H3", "/hw/stop");
  r.success = true;
  r.message = "IDLE";
}

void HardwareStateMachine::on_reset(std_srvs::srv::Trigger::Response & r)
{
  std::unique_lock<std::mutex> lock(mutex_);
  if (state_ != HwState::FAULT) {
    r.success = false;
    r.message = std::string("not FAULT (") + hw_state_name(state_) + ")";
    return;
  }
  const bool estop = estop_;
  estop_ = false;  // the operator's reset clears the emergency stop latch
  auto c = evaluate(false, true);
  if (!c.faults.empty() || !c.not_ready.empty()) {  // H7
    estop_ = estop;
    auto reasons = describe(c.faults);
    reasons.insert(reasons.end(), c.not_ready.begin(), c.not_ready.end());
    r.success = false;
    r.message = "reset refused: " + join(reasons);
    refuse("H7", c.faults, r.message);
    return;
  }
  if (!switch_client_->service_is_ready()) {
    estop_ = estop;
    r.success = false;
    r.message = "reset refused: switch_controller service not available";
    refuse("H7", {}, r.message);
    return;
  }
  // H6: re-activate the drive controller, then IDLE.
  auto req = std::make_shared<controller_manager_msgs::srv::SwitchController::Request>();
  req->activate_controllers = {drive_controller_};
  req->strictness = controller_manager_msgs::srv::SwitchController::Request::BEST_EFFORT;
  req->timeout = rclcpp::Duration(2s);
  auto future = switch_client_->async_send_request(req);
  lock.unlock();  // the response arrives on the clients callback group
  const bool answered = future.wait_for(3s) == std::future_status::ready;
  lock.lock();
  if (!answered || !future.get()->ok) {
    estop_ = estop;
    r.success = false;
    r.message = "reset refused: could not activate " + drive_controller_ +
      (answered ? ": " + future.get()->message : std::string(" (no answer)"));
    refuse("H7", {}, r.message);
    return;
  }
  // The switch succeeded: update the cached controller list now instead of waiting for the next poll,
  // which still says inactive and would fault right away.
  controllers_[drive_controller_] = "active";
  // The drive controller publishes again from now on; give its topics a fresh timer.
  for (auto & w : watches_) {
    if (w.drive_topic) {
      w.last = now();
    }
  }
  faults_.clear();
  set_state(HwState::IDLE, "H6", "/hw/reset");
  r.success = true;
  r.message = "IDLE";
}

void HardwareStateMachine::set_state(uint8_t s, const std::string & row, const std::string & reason)
{
  const auto from = state_;
  state_ = s;
  RCLCPP_INFO(get_logger(), "%s -> %s [%s] (%s)", hw_state_name(from), hw_state_name(s), row.c_str(), reason.c_str());
  publish_event(from, FaultCode(), row, reason);
  publish_state(true);
}

void HardwareStateMachine::refuse(
  const std::string & row, const std::vector<FaultCode> & faults, const std::string & message)
{
  RCLCPP_WARN(get_logger(), "%s", message.c_str());
  publish_event(state_, faults.empty() ? FaultCode() : faults.front(), row, message);
}

std::string HardwareStateMachine::state_line() const
{
  std::ostringstream o;
  o << "State: " << hw_state_name(state_);
  if (!faults_.empty()) {
    o << " | code: " << faults_.front().code << " | " << faults_.front().detail;
  }
  if (battery_enabled_ && !battery_.empty()) {
    o << " | battery: " << std::fixed << std::setprecision(2) << battery_median() << " V";
  }
  return o.str();
}

void HardwareStateMachine::publish_event(
  uint8_t from, const FaultCode & f, const std::string & row, const std::string & reason)
{
  MissionEvent e;
  e.header.stamp = now();
  e.machine = MissionEvent::MACHINE_HARDWARE;
  e.from_state = from;
  e.to_state = state_;
  e.reason = row + ": " + reason;
  e.fault = f;
  e.state_line = state_line();
  event_pub_->publish(e);
}

void HardwareStateMachine::publish_state(bool force)
{
  const auto t = now();
  if (!force && last_state_pub_.nanoseconds() != 0 && (t - last_state_pub_).seconds() < 1.0 &&
    state_ == last_published_state_ && faults_.size() == last_published_faults_)
  {
    return;
  }
  HwState s;
  s.header.stamp = t;
  s.state = state_;
  s.faults = faults_;
  s.warnings = warnings_;
  s.battery_voltage = (battery_enabled_ && !battery_.empty()) ? static_cast<float>(battery_median()) : NAN;
  state_pub_->publish(s);
  last_state_pub_ = t;
  last_published_state_ = state_;
  last_published_faults_ = faults_.size();
}

}  // namespace logicat_mission
