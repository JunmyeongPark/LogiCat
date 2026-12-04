#!/bin/bash
# Nav2 CPU/rate check on the Pi WITHOUT the robot: an isolated ROS domain (77, localhost only), static TFs
# map->odom->base_link, a blank 6x6 m /map, the real-robot Nav2 profile, and one goal 1 m ahead.
# Nothing subscribes to the hardware, so nothing moves. The robot pose never changes, so the controller
# runs until the progress checker gives up; that is enough to see whether MPPI keeps its rate on the Pi 4.
# BOXES=1 puts five 0.3 x 0.2 m boxes around the robot and the goal (two of them 0.44 m apart across the path),
# so the costmaps have obstacles near the trajectories and the MPPI footprint checks actually run.
# MODE=approach follows the goal in the APPROACH mode instead (nav2.yaml Approach controller, precise_goal_checker,
# approach_progress_checker; added 2026-12-03), chosen through the tree's selector topics. Same MPPI batch and
# horizon as FollowPath, so it must hold the same 20 Hz.
# Run on the Pi with bringup OFF:  ssh windforce08@windforce08-rbp4.local 'bash -s' < pi_nav2_load.sh
#                       APPROACH:  ssh windforce08@windforce08-rbp4.local 'MODE=approach bash -s' < pi_nav2_load.sh
W=/tmp/logicat_navload; rm -rf $W; mkdir -p $W
source /opt/ros/lyrical/setup.bash; source ~/LogiCat/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_HOME=$W ROS_LOG_DIR=$W/log
unset ROS_STATIC_PEERS
# Bringup (domain 31) may stay up: this test's Nav2 lives in domain 77 with localhost-only discovery, so its
# commands cannot reach the wheels, and the measured load then includes the hardware loop.
pgrep -f "[r]os2_control_node" >/dev/null && echo "(bringup running in its own domain: load includes it)"
RES=${RES:-0.03}   # blank map resolution [m]; match nav2.yaml (3 cm since 2026-12-01)
BOXES=${BOXES:-0}
MODE=${MODE:-normal}
echo "mode: $MODE"

# The tree's selector nodes subscribe reliable + transient_local, so a latched message reaches them whenever
# they start. Only used with MODE=approach.
cat > $W/mode_select.py <<'PYEOF'
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('mode_select')
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
pubs = []
for topic, value in (('controller_selector', 'Approach'), ('goal_checker_selector', 'precise_goal_checker'),
                     ('progress_checker_selector', 'approach_progress_checker')):
    pubs.append(n.create_publisher(String, topic, q)); pubs[-1].publish(String(data=value))
rclpy.spin(n)
PYEOF

cat > $W/blank_map.py <<EOF
RES = $RES
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
rclpy.init(); n = rclpy.create_node('blank_map')
p = n.create_publisher(OccupancyGrid, '/map', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
m = OccupancyGrid(); m.header.frame_id = 'map'; m.info.resolution = RES
m.info.width = m.info.height = int(round(6.0 / RES))   # 6 x 6 m, about the maze
m.info.origin.position.x = m.info.origin.position.y = -3.0; m.info.origin.orientation.w = 1.0
m.data = [0] * (m.info.width * m.info.height)
if $BOXES:
    W = m.info.width
    for cx, cy, sx, sy in ((0.55, 0.32, 0.30, 0.20), (0.55, -0.32, 0.30, 0.20), (0.0, 0.50, 0.20, 0.30),
                           (-0.45, -0.30, 0.30, 0.20), (1.25, 0.35, 0.20, 0.30)):
        for j in range(int((cy - sy / 2 + 3.0) / RES), int((cy + sy / 2 + 3.0) / RES)):
            for i in range(int((cx - sx / 2 + 3.0) / RES), int((cx + sx / 2 + 3.0) / RES)):
                m.data[j * W + i] = 100
def pub():
    m.header.stamp = n.get_clock().now().to_msg(); p.publish(m)
pub(); n.create_timer(2.0, pub); rclpy.spin(n)
EOF

T="timeout --signal=INT --kill-after=10"
setsid -f $T 150 ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom > $W/tf1.log 2>&1 < /dev/null
setsid -f $T 150 ros2 run tf2_ros static_transform_publisher --frame-id odom --child-frame-id base_link > $W/tf2.log 2>&1 < /dev/null
setsid -f $T 150 python3 $W/blank_map.py > $W/map.log 2>&1 < /dev/null
[ "$MODE" = approach ] && setsid -f $T 150 python3 $W/mode_select.py > $W/select.log 2>&1 < /dev/null
setsid -f $T 140 ros2 launch turtlebot3_manipulation_bringup slam_navigation.launch.py start_cartographer:=false \
  max_speed:=0.1 max_turn:=0.8 reverse:=false backup:=false > $W/nav.log 2>&1 < /dev/null
t0=$(date +%s)
for i in $(seq 1 90); do grep -q "Managed nodes are active" $W/nav.log && break; sleep 1; done
echo "Nav2 active after $(( $(date +%s) - t0 )) s"
top -b -n 1 -o %CPU | sed -n 7,12p | cut -c1-100 > $W/top_idle.txt
echo "== idle (Nav2 up, no goal)"; cat $W/top_idle.txt

timeout 40 ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}" > $W/goal.log 2>&1 &
sleep 3
timeout 12 ros2 topic hz /cmd_vel_nav --window 100 > $W/hz.log 2>&1 &
timeout 4 ros2 topic echo /cmd_vel_nav --field twist.linear.x > $W/vx.log 2>&1 &   # done before the last top sample
top -b -n 4 -d 2.5 -o %CPU > $W/top_goal.txt
wait
echo "== while following the goal (last top sample)"; awk '/^top -/{n++} n==4' $W/top_goal.txt | sed -n 3,4p; awk '/^top -/{n++} n==4' $W/top_goal.txt | sed -n 7,12p | cut -c1-100
echo "== controller output rate /cmd_vel_nav"; grep -E "average rate" $W/hz.log | tail -2
echo "== controller warnings"; grep -acE "missed its desired rate" $W/nav.log | sed 's/^/missed-rate warnings: /'
grep -aE "missed its desired rate|Control loop" $W/nav.log | sed -e "s/\x1b\[[0-9;]*m//g" | cut -c1-170 | head -4
echo "== which controller drove (the controller server logs its choice only at debug level)"
awk '/^-?[0-9.]+$/ {v = $1 < 0 ? -$1 : $1; if (v > m) m = v; n++} END {printf "max forward command %.3f m/s over %d samples (FollowPath up to 0.10 here, Approach 0.04)\n", m, n}' $W/vx.log
echo "== errors"; grep -aE "\[ERROR\]|\[FATAL\]" $W/nav.log | sed -e "s/\x1b\[[0-9;]*m//g" | cut -c1-170 | sort | uniq -c | sort -rn | head -8
echo "== goal result"; grep -aE "Goal (accepted|finished|rejected)|status" $W/goal.log | tail -2
echo "temp: $(cat /sys/class/thermal/thermal_zone0/temp)"

pkill -INT -f "[s]lam_navigation.launch.py start_cartographer:=false" ; pkill -INT -f "[b]lank_map.py"; pkill -INT -f "[s]tatic_transform_publisher --frame-id"
pkill -INT -f "[l]ogicat_navload/mode_select.py"
for i in $(seq 1 20); do pgrep -f "[c]omponent_container|[s]lam_navigation.launch|[b]lank_map|[l]ogicat_navload/mode_select|[s]tatic_transform_publisher" >/dev/null || break; sleep 1; done
pgrep -fa "[c]omponent_container|[s]lam_navigation.launch|[b]lank_map|[l]ogicat_navload/mode_select|[s]tatic_transform_publisher" && echo "LEFTOVER PROCESSES" || echo "cleaned up after ${i}s"
