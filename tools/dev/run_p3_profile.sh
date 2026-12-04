#!/usr/bin/env bash
# Headless Isaac Auto SLAM run in the Project 3 map with logging, then map save and full cleanup.
# Usage: src/tools/dev/run_p3_profile.sh OUTDIR TAG [auto_slam.launch.py args...]
#   e.g. run_p3_profile.sh /tmp/runs real1 max_speed:=0.1 max_turn:=0.8 reverse:=false backup:=false
# Writes OUTDIR/TAG.{isaac,robot,slam,monitor}.log, TAG.csv (truth pose), TAG.cmd.csv, TAG.tf.json, TAG.map.*
# Evaluate: python3 src/tools/dev/bestfit.py OUTDIR/TAG.map.yaml OUTDIR/TAG.tf.json src/sim/worlds/project3/usd/arena/common_map.usda
OUT=$1; TAG=$2; shift 2
DIR=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT"
cd "$DIR/../../.."; source install/setup.bash
export ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_STATIC_PEERS
cleanup() {
  for pat in "[a]uto_slam.launch.py" "[r]obot.launch.py mode:=isaac"; do pkill -INT -f "$pat"; done; sleep 8
  pkill -TERM -f "[s]rc/sim/scene.py"; pkill -f "[s]tate_logger.py|[e]xplore_monitor.py|[c]md_logger.py"; sleep 8
  for pat in "[s]rc/sim/scene.py" "[r]os2_control_node" "[r]obot_state_publisher --ros" "[c]omponent_container" \
             "[t]urtlebot3_manipulation_cartographer/lib" "[o]ccupancy_grid_node" "[e]xplore_lite/lib" "[c]ontroller_manager/spawner" \
             "[a]uto_slam.launch.py" "[r]obot.launch.py mode:=isaac"; do pkill -KILL -f "$pat"; done
}
python3 src/tools/export_urdf.py simulation/waffle.urdf
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" setsid -f ~/pa-course/.venv-isaacsim/bin/python src/sim/scene.py \
  simulation/waffle.urdf --output simulation --world src/sim/worlds/project3/usd/project3_layout.usda --start 0.55 0.55 0 \
  --no-cameras --headless > "$OUT/$TAG.isaac.log" 2>&1 < /dev/null
until ros2 topic list --no-daemon 2>/dev/null | grep -q "^/isaac/ground_truth/pose$"; do sleep 2; done
setsid -f python3 "$DIR/state_logger.py" "$OUT/$TAG.csv" > /dev/null 2>&1 < /dev/null
setsid -f python3 "$DIR/cmd_logger.py" "$OUT/$TAG.cmd.csv" > /dev/null 2>&1 < /dev/null
setsid -f ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=isaac > "$OUT/$TAG.robot.log" 2>&1 < /dev/null
sleep 12
setsid -f ros2 launch turtlebot3_manipulation_bringup auto_slam.launch.py use_sim_time:=true "$@" > "$OUT/$TAG.slam.log" 2>&1 < /dev/null
sleep 25
python3 "$DIR/explore_monitor.py" "$OUT/$TAG.tf.json" 900 120 > "$OUT/$TAG.monitor.log" 2>&1
ros2 run nav2_map_server map_saver_cli -f "$OUT/$TAG.map" --ros-args -p use_sim_time:=true > /dev/null 2>&1
cleanup
echo done
