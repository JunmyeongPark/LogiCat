#include "logicat_mission/planning/planning_master.hpp"

#include <chrono>
#include <sstream>

using logicat_interfaces::msg::MissionEvent;

namespace logicat_mission
{

PlanningMaster::PlanningMaster(const rclcpp::NodeOptions & options)
: Node("planning_master", options)
{
  const double rate = declare_parameter("rate", 10.0);
  targets_ = std::make_unique<TargetPlanner>(*this);
  MissionLimits limits;
  const auto limit = [this](const char * name, int def) {return static_cast<uint8_t>(declare_parameter(name, def));};
  limits.plan_attempts = limit("limits.plan_attempts", limits.plan_attempts);
  limits.track_replans = limit("limits.track_replans", limits.track_replans);
  limits.reobserve = limit("limits.reobserve", limits.reobserve);
  limits.grasp_retries = limit("limits.grasp_retries", limits.grasp_retries);
  limits.fine_approach = limit("limits.fine_approach", limits.fine_approach);
  limits.faults_per_mission = limit("limits.faults_per_mission", limits.faults_per_mission);
  sm_ = std::make_unique<MissionStateMachine>(*targets_, limits);
  sm_->context().objects_goal = static_cast<uint8_t>(declare_parameter("objects_goal", 3));

  auto sink = [this](const Event & e) {post(e);};
  planner_ = std::make_unique<PathPlanner>(*this, sink);
  tracker_ = std::make_unique<PathTracker>(*this, sink);
  search_ = std::make_unique<Search>(*this, sink);
  pick_ = std::make_unique<Pick>(*this, sink);
  place_ = std::make_unique<Place>(*this, sink);

  // hw.run / hw.not_run are edges of the hardware state (9.2.1).
  hw_sub_ = create_subscription<HwState>(
    "/hw/state", rclcpp::QoS(1).reliable().transient_local(), [this](HwState::ConstSharedPtr m) {
      const bool was_run = hw_seen_ && hw_state_ == HwState::RUN;
      const bool is_run = m->state == HwState::RUN;
      hw_state_ = m->state;
      hw_seen_ = true;
      if (is_run != was_run) {
        Event e;
        e.type = is_run ? EventType::HwRun : EventType::HwNotRun;
        post(e);
      }
    });
  state_pub_ = create_publisher<MissionState>("/mission/state", rclcpp::QoS(1).reliable().transient_local());
  event_pub_ = create_publisher<MissionEvent>("/mission/events", 20);
  reset_srv_ = create_service<std_srvs::srv::Trigger>(
    "/mission/reset",
    [this](std_srvs::srv::Trigger::Request::SharedPtr, std_srvs::srv::Trigger::Response::SharedPtr r) {
      Event e;
      e.type = EventType::MissionReset;
      post(e);
      r->success = true;
      r->message = "reset queued";
    });
  timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() {tick();});
  publish_state(true);
}

void PlanningMaster::post(const Event & e)
{
  std::lock_guard<std::mutex> lock(queue_mutex_);
  queue_.push_back(e);
}

void PlanningMaster::tick()
{
  std::deque<Event> events;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    events.swap(queue_);
  }
  for (const auto & e : events) {
    if (auto t = sm_->handle(e)) {
      apply(*t);
    }
  }
  publish_state(false);
}

void PlanningMaster::apply(const Transition & t)
{
  if (t.cancel_requests) {
    cancel_all();
  }
  RCLCPP_INFO(
    get_logger(), "%s -> %s [%s] %s", mission_state_name(t.from), mission_state_name(t.to), t.row.c_str(),
    t.reason.c_str());
  MissionEvent e;
  e.header.stamp = now();
  e.machine = MissionEvent::MACHINE_MISSION;
  e.from_state = t.from;
  e.to_state = t.to;
  e.reason = t.row + ": " + t.reason;
  e.fault = sm_->context().fault;
  e.state_line = state_line();
  event_pub_->publish(e);
  if (t.run_entry) {
    enter(t.to);
  }
  publish_state(true);
}

void PlanningMaster::enter(uint8_t /*state*/)
{
  // TODO(9.2.3 entry actions): bump context request_id and start the module of the new state, e.g.
  //   FAULT -> cancel, stop, recovery (arm to carry pose if holding, else drive pose) -> RecoveryResult
  //   SEARCH -> search_->start(id, detect_bins), PATH_PLANNING -> planner_->start(id, task), ...
}

void PlanningMaster::cancel_all()
{
  planner_->cancel();
  tracker_->cancel();
  search_->cancel();
  pick_->cancel();
  place_->cancel();
}

std::string PlanningMaster::state_line() const
{
  const auto & c = sm_->context();
  std::ostringstream o;
  o << "State: " << mission_state_name(sm_->state());
  if (!c.fault.code.empty() && sm_->state() == MissionState::FAULT) {
    o << " | code: " << c.fault.code;
  }
  o << " | placed: " << static_cast<int>(c.objects_placed) << "/" << static_cast<int>(c.objects_goal);
  return o.str();
}

void PlanningMaster::publish_state(bool force)
{
  const auto t = now();
  if (!force && last_state_pub_.nanoseconds() != 0 && (t - last_state_pub_).seconds() < 1.0 &&
    sm_->state() == last_published_state_)
  {
    return;
  }
  const auto & c = sm_->context();
  MissionState s;
  s.header.stamp = t;
  s.state = sm_->state();
  s.task_kind = static_cast<uint8_t>(c.task.kind);
  s.target_id = c.task.target_id;
  s.attempt = c.task.attempt;
  s.objects_placed = c.objects_placed;
  s.objects_goal = c.objects_goal;
  s.fault = c.fault;
  s.recoverable = c.recoverable;
  s.state_line = state_line();
  state_pub_->publish(s);
  last_state_pub_ = t;
  last_published_state_ = s.state;
}

}  // namespace logicat_mission
