// mission_node: the hardware state machine and planning_master in one process (both run on the Pi).
// Each is its own node with its own parameters (config/mission.yaml).
// --hardware-only: the hardware state machine alone. RUN then starts no module, so H1-H7 can be checked on
// the real robot without the arm moving (mission.launch.py hardware_only:=true).
#include <algorithm>
#include <memory>
#include <string>

#include "logicat_mission/planning/planning_master.hpp"
#include "logicat_mission/state/hardware_state_machine.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  const auto args = rclcpp::remove_ros_arguments(argc, argv);
  const bool hardware_only = std::find(args.begin(), args.end(), std::string("--hardware-only")) != args.end();
  auto hardware = std::make_shared<logicat_mission::HardwareStateMachine>();
  std::shared_ptr<logicat_mission::PlanningMaster> planning;
  if (!hardware_only) {
    planning = std::make_shared<logicat_mission::PlanningMaster>();
  } else {
    RCLCPP_WARN(hardware->get_logger(), "--hardware-only: planning_master not started, RUN moves nothing");
  }
  // Two threads: the hardware node waits on controller_manager answers in /hw/reset.
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(hardware);
  if (planning) {
    exec.add_node(planning);
  }
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
