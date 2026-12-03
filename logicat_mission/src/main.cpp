// mission_node: the hardware state machine and planning_master in one process (both run on the Pi).
// Each is its own node with its own parameters (config/mission.yaml).
#include <memory>

#include "logicat_mission/planning/planning_master.hpp"
#include "logicat_mission/state/hardware_state_machine.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto hardware = std::make_shared<logicat_mission::HardwareStateMachine>();
  auto planning = std::make_shared<logicat_mission::PlanningMaster>();
  // Two threads: the hardware node waits on controller_manager answers in /hw/reset.
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 3);
  exec.add_node(hardware);
  exec.add_node(planning);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
