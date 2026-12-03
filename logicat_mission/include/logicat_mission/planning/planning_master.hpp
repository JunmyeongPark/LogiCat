// planning_master: runs the mission state machine, owns the modules, turns ROS inputs and module results into
// events (docs/state-machine-design.md 1, 9.2). Publishes /mission/state and /mission/events.
#pragma once

#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include "logicat_interfaces/msg/mission_event.hpp"
#include "logicat_mission/planning/path_planner.hpp"
#include "logicat_mission/planning/path_tracker.hpp"
#include "logicat_mission/planning/target_planner.hpp"
#include "logicat_mission/state/mission_state_machine.hpp"
#include "logicat_mission/tasks/pick.hpp"
#include "logicat_mission/tasks/place.hpp"
#include "logicat_mission/tasks/search.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace logicat_mission
{

class PlanningMaster : public rclcpp::Node
{
public:
  explicit PlanningMaster(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void post(const Event & e);   // thread-safe, from module callbacks
  void tick();                  // drain events, run the state machine
  void apply(const Transition & t);
  void enter(uint8_t state);    // entry actions of 9.2.3. TODO
  void cancel_all();
  std::string state_line() const;
  void publish_state(bool force);

  std::unique_ptr<TargetPlanner> targets_;
  std::unique_ptr<MissionStateMachine> sm_;
  std::unique_ptr<PathPlanner> planner_;
  std::unique_ptr<PathTracker> tracker_;
  std::unique_ptr<Search> search_;
  std::unique_ptr<Pick> pick_;
  std::unique_ptr<Place> place_;

  std::mutex queue_mutex_;
  std::deque<Event> queue_;
  uint8_t hw_state_{HwState::IDLE};
  bool hw_seen_{false};
  rclcpp::Time last_state_pub_;
  uint8_t last_published_state_{255};

  rclcpp::Subscription<HwState>::SharedPtr hw_sub_;
  rclcpp::Publisher<MissionState>::SharedPtr state_pub_;
  rclcpp::Publisher<logicat_interfaces::msg::MissionEvent>::SharedPtr event_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace logicat_mission
