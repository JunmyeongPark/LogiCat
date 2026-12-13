cmake_minimum_required(VERSION 3.8)
project(logicat_mission)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(action_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(logicat_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# State machines and modules (everything but main), shared by the node and the tests.
add_library(${PROJECT_NAME}_core
  src/state/hardware_state_machine.cpp
  src/state/mission_state_machine.cpp
  src/planning/planning_master.cpp
  src/planning/robot_state.cpp
  src/planning/target_planner.cpp
  src/planning/coverage.cpp
  src/planning/path_planner.cpp
  src/planning/path_tracker.cpp
  src/planning/turn_clearance.cpp
  src/planning/obstacle_grid.cpp
  src/planning/astar.cpp
  src/tasks/arm_motion.cpp
  src/tasks/floor_geometry.cpp
  src/tasks/search.cpp
  src/tasks/pick.cpp
  src/tasks/place.cpp)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${action_msgs_TARGETS}
  ${controller_manager_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${logicat_interfaces_TARGETS}
  ${nav_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros)

add_executable(mission_node src/main.cpp)
target_link_libraries(mission_node PRIVATE ${PROJECT_NAME}_core)

install(TARGETS ${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS mission_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(FILES test/mission_mock.yaml DESTINATION share/${PROJECT_NAME}/test)
install(PROGRAMS test/mission_mock_world.py test/hardware_mock_check.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Transition table of docs/state-machine-design.md 9.2.3, one test per row.
  ament_add_gtest(test_mission_state_machine test/test_mission_state_machine.cpp)
  target_link_libraries(test_mission_state_machine ${PROJECT_NAME}_core)
  # Camera detection -> map with the floor plane (docs 4.4).
  ament_add_gtest(test_floor_geometry test/test_floor_geometry.cpp)
  target_link_libraries(test_floor_geometry ${PROJECT_NAME}_core)
  # Camera coverage and frontier goals of the explore phase (docs/mission-flow.md).
  ament_add_gtest(test_coverage test/test_coverage.cpp)
  target_link_libraries(test_coverage ${PROJECT_NAME}_core)

  ament_add_gtest(test_turn_clearance test/test_turn_clearance.cpp)
  target_link_libraries(test_turn_clearance ${PROJECT_NAME}_core)

  ament_add_gtest(test_obstacle_grid test/test_obstacle_grid.cpp)
  target_link_libraries(test_obstacle_grid ${PROJECT_NAME}_core)

  ament_add_gtest(test_control_window test/test_control_window.cpp)
  target_link_libraries(test_control_window ${PROJECT_NAME}_core)

  # Recorded camera objects that must show up in a view and do not are removed (check_unseen).
  ament_add_gtest(test_target_unseen test/test_target_unseen.cpp)
  target_link_libraries(test_target_unseen ${PROJECT_NAME}_core)
  # Every bin shows its tag; bin-front looks from different spots (user 2026-12-12).
  ament_add_gtest(test_target_bins test/test_target_bins.cpp)
  target_link_libraries(test_target_bins ${PROJECT_NAME}_core)

  ament_add_gtest(test_hardware_rows test/test_hardware_rows.cpp)
  target_link_libraries(test_hardware_rows ${PROJECT_NAME}_core)

  # Mission flow on three virtual mazes with a faked world (docs/mission-flow.md).
  ament_add_gtest_executable(sim_mission_flow test/sim_mission_flow.cpp)
  target_link_libraries(sim_mission_flow ${PROJECT_NAME}_core)
  ament_add_test(sim_mission_flow COMMAND $<TARGET_FILE:sim_mission_flow> TIMEOUT 60)
endif()

ament_package()
