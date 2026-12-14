#!/usr/bin/env bash
# [노트북] Kit simulation in RViz: our localization (C++ helpers + AMCL) and control_master (Pure Pursuit) on a fake
# robot (sim.launch.py). Local only (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST), its own ROS domain, so it never
# reaches a real robot. Ctrl+C stops everything.
#
#   sim/sim.sh                                  team maze maps/arena_p3.yaml, start (0.55, 0.55, 0 deg)
#   sim/sim.sh start_error_x:=0.15 start_error_yaw:=20      robot not where AMCL starts
#   sim/sim.sh yawcomp:=off gyro_bias:=0.01                 compare without yaw_compensation
#   sim/sim.sh reverse:=true                                clicked goals are driven backward
#   sim/sim.sh map:=/path/map.yaml start_x:=0 start_y:=0
# Any sim.launch.py argument can be added (see `ros2 launch sim/sim.launch.py --show-args`).
#
# Env: WS_SETUP  workspace setup.bash with logicat_localization, logicat_control, logicat_interfaces and
#                turtlebot3_manipulation_description built (default ~/logicat_ws/install/setup.bash)
#      SIM_DOMAIN  ROS domain (default 95)
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
set +u
source "${ROS_SETUP:-/opt/ros/lyrical/setup.bash}"
WS_SETUP="${WS_SETUP:-$HOME/logicat_ws/install/setup.bash}"
[ -f "$WS_SETUP" ] || { echo "workspace not found: $WS_SETUP (set WS_SETUP)"; exit 1; }
source "$WS_SETUP"
export ROS_DOMAIN_ID=${SIM_DOMAIN:-95} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTDDS_DEFAULT_PROFILES_FILE
for p in logicat_localization logicat_control logicat_interfaces turtlebot3_manipulation_description nav2_amcl \
         nav2_rviz_plugins; do
  ros2 pkg prefix "$p" >/dev/null 2>&1 || { echo "missing package: $p (colcon build it / apt install)"; exit 1; }
done
echo "[sim] ROS_DOMAIN_ID=$ROS_DOMAIN_ID (localhost). Other terminal: export ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST"
exec ros2 launch "$HERE/sim.launch.py" "$@"
