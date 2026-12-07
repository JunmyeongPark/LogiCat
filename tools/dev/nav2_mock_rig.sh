#!/bin/bash
# PC mock rig: the real-robot Nav2 profile (slam_navigation.launch.py, Nav2 only) on a saved map, with Nav2's
# loopback simulator standing in for the robot and for Cartographer (it publishes map -> odom -> base_footprint
# and a scan ray-cast from the map). Domain 96 (RIG_DOMAIN), localhost only: nothing reaches the robot. Not 97:
# the state-machine mock tests use 97 on the same PC (2026-12-03 both ran at once and mixed). The rig refuses to
# start when its domain already has nodes.
# drive_emulator.py sits between /cmd_vel and the simulator: the driver's 0.01 m/s / 0.01 rad/s steps,
# 0.07 s dead time, 0.03 s lag (real robot 2026-12-02). The scan has the real rear blind sector (+-19 deg).
# Use it to check a nav2.yaml change and the drive tools (nav_mode.py, floor_objects_check.py) before the robot.
#
#   tools/dev/nav2_mock_rig.sh [MAP.yaml] [X Y YAW_DEG]      Ctrl+C stops everything
#   other terminal: source install/setup.bash; export ROS_DOMAIN_ID=96 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
#
# Env: RIG_DOMAIN ROS domain (default 96)
#      NAV_ARGS   extra slam_navigation.launch.py arguments (default: the real profile below)
#      IDEAL=1    no wheel emulation          RIG_DIR  log folder (default /tmp/logicat_mockrig)
#      DURATION   stop by itself after this many seconds (default: run until Ctrl+C)
set -m
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$HERE/../lyrical_env.bash"
MAP=${1:-$HERE/../../maps/maze_empty_20261202.yaml}
X=${2:-0.0}; Y=${3:-0.0}; YAW=${4:-0.0}
W=${RIG_DIR:-/tmp/logicat_mockrig}; rm -rf "$W"; mkdir -p "$W"
export ROS_DOMAIN_ID=${RIG_DOMAIN:-96} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR=$W/log
unset ROS_STATIC_PEERS FASTDDS_DEFAULT_PROFILES_FILE
others=$(timeout -s KILL 15 ros2 node list --no-daemon 2>/dev/null)
if [ -n "$others" ]; then
  echo "ERROR: domain $ROS_DOMAIN_ID already has nodes (another test?); set RIG_DOMAIN:"; echo "$others" | head -5
  exit 1
fi
NAV_ARGS=${NAV_ARGS:-max_speed:=0.08 max_turn:=0.4 reverse:=false backup:=false}
PARAMS=$(ros2 pkg prefix turtlebot3_manipulation_bringup)/share/turtlebot3_manipulation_bringup/config/nav2.yaml
EMU=""; [ "${IDEAL:-0}" = 1 ] && EMU="--ideal"

cat > "$W/rig.launch.py" <<EOF
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode, Node
SIM = {'use_sim_time': True}
def generate_launch_description():
    return LaunchDescription([
        LifecycleNode(package='nav2_map_server', executable='map_server', name='map_server', namespace='',
                      autostart=True, parameters=[{'yaml_filename': '$MAP'}, SIM]),
        # Rear blind sector of the LDS-03 (about +-19 deg behind, the arm base): scan only -2.81..2.81 rad.
        LifecycleNode(package='nav2_loopback_sim', executable='loopback_simulator', name='loopback_simulator',
                      namespace='', autostart=True, remappings=[('cmd_vel', 'cmd_vel_sim')],
                      parameters=['$PARAMS', SIM, {'scan_frame_id': 'base_scan', 'scan_angle_min': -2.81,
                                                   'scan_angle_max': 2.81, 'scan_range_max': 8.0,
                                                   'enable_stamped_cmd_vel': True}]),
        # URDF: base_footprint -> base_link 0.010 up, LDS-03 (base_scan) at x -0.024, 0.122 above base_link.
        Node(package='tf2_ros', executable='static_transform_publisher', parameters=[SIM],
             arguments=['--z', '0.010', '--frame-id', 'base_footprint', '--child-frame-id', 'base_link']),
        Node(package='tf2_ros', executable='static_transform_publisher', parameters=[SIM],
             arguments=['--x', '-0.024', '--z', '0.122', '--frame-id', 'base_link', '--child-frame-id', 'base_scan']),
        Node(executable='$HERE/drive_emulator.py', name='drive_emulator', parameters=[SIM], arguments=['$EMU'] if '$EMU' else []),
    ])
EOF

pids=()
cleanup() {
  trap - INT TERM EXIT
  for p in "${pids[@]}"; do kill -INT -- -"$p" 2>/dev/null; done
  for i in $(seq 1 20); do
    alive=0; for p in "${pids[@]}"; do kill -0 -- -"$p" 2>/dev/null && alive=1; done
    [ $alive = 0 ] && break; sleep 0.5
  done
  for p in "${pids[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done
  echo "mock rig stopped (logs: $W)"
}
trap cleanup INT TERM EXIT

ros2 launch "$W/rig.launch.py" > "$W/rig.log" 2>&1 < /dev/null & pids+=($!)
# shellcheck disable=SC2086
ros2 launch turtlebot3_manipulation_bringup slam_navigation.launch.py start_cartographer:=false use_sim_time:=true \
  $NAV_ARGS > "$W/nav.log" 2>&1 < /dev/null & pids+=($!)

# The simulator starts publishing the clock and TFs once it has a pose. Resend until map -> base_link exists.
python3 - "$X" "$Y" "$YAW" <<'EOF'
import math, sys, time
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer, TransformListener
x, y, yaw = float(sys.argv[1]), float(sys.argv[2]), math.radians(float(sys.argv[3]))
rclpy.init(); n = rclpy.create_node('rig_initialpose')
pub = n.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
tf = Buffer(); TransformListener(tf, n)
m = PoseWithCovarianceStamped(); m.header.frame_id = 'map'
m.pose.pose.position.x, m.pose.pose.position.y = x, y
m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
end = time.monotonic() + 60
while time.monotonic() < end:
    pub.publish(m)
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.0:
        rclpy.spin_once(n, timeout_sec=0.1)
    if tf.can_transform('map', 'base_link', rclpy.time.Time()):
        print(f'robot placed at ({x:+.2f}, {y:+.2f}, {math.degrees(yaw):+.0f} deg)'); break
else:
    print('ERROR: no map -> base_link after 60 s (see rig.log)')
rclpy.try_shutdown()
EOF

for i in $(seq 1 90); do grep -q "Managed nodes are active" "$W/nav.log" && break; sleep 1; done
grep -q "Managed nodes are active" "$W/nav.log" && echo "Nav2 active after ${i} s (domain $ROS_DOMAIN_ID, logs $W)" \
  || { echo "ERROR: Nav2 not active after 90 s:"; grep -aE "\[ERROR\]|\[FATAL\]" "$W/nav.log" | head -5; }
# Wait in the background so INT / TERM run the cleanup at once (a foreground sleep would delay the trap).
if [ -n "$DURATION" ]; then sleep "$DURATION" & wait $!; else echo "Ctrl+C to stop"; wait; fi
