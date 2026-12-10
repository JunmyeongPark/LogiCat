cmake_minimum_required(VERSION 3.16)
project(mission_astar_cli CXX)
# Links the team's installed logicat_mission_core (planning A*), nothing copied. Build:
#   cmake -S . -B build && cmake --build build
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(logicat_interfaces REQUIRED)
set(LM $ENV{HOME}/workspaces/LogiCat_ws/install/logicat_mission)
add_executable(mission_astar_cli mission_astar_cli.cpp)
target_compile_features(mission_astar_cli PRIVATE cxx_std_17)
target_include_directories(mission_astar_cli PRIVATE ${LM}/include/logicat_mission)
target_link_libraries(mission_astar_cli ${LM}/lib/liblogicat_mission_core.so rclcpp::rclcpp ${nav_msgs_TARGETS} ${logicat_interfaces_TARGETS})
set_target_properties(mission_astar_cli PROPERTIES BUILD_RPATH ${LM}/lib)
