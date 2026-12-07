#!/bin/bash
# Planning time of the GridBased planner on the saved maze maps, WITHOUT the robot: Smac State Lattice (nav2.yaml
# since 2026-12-03) and NavFn (planner:=navfn, the planner before) one after the other, with the same start / goal
# pairs every run (plan_bench.py, fixed seed). Each run: isolated ROS domain (77, localhost only), static TFs
# map -> odom -> base_link, map_server with the map, the real-robot Nav2 profile (slam_navigation.launch.py without
# Cartographer), then only /compute_path_to_pose calls. No goal reaches the controller and nothing talks to the
# hardware, so nothing moves. The state machine allows 2 s per plan (docs/state-machine-design.md 9.4).
#
#   Pi:  ssh -t windforce08@windforce08-rbp4.local '~/LogiCat/src/tools/dev/pi_plan_bench.sh'  (src/ synced first;
#        -t so that Ctrl+C reaches the script)
#   PC:  tools/dev/pi_plan_bench.sh            (the same test, for comparison)
# Env: PLANNERS  default "lattice navfn"       MAPS  default "maze_empty_20261202 maze_boxes5_20261202" (maps/)
#      PAIRS     start / goal pairs per map (30)
#      BENCH_DOMAIN (77)   BENCH_DIR (/tmp/logicat_planbench: logs and plan_bench.csv)
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
source "$HERE/../lyrical_env.bash"
W=${BENCH_DIR:-/tmp/logicat_planbench}; rm -rf "$W"; mkdir -p "$W"
export ROS_DOMAIN_ID=${BENCH_DOMAIN:-77} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_HOME=$W ROS_LOG_DIR=$W/log
unset ROS_STATIC_PEERS FASTDDS_DEFAULT_PROFILES_FILE
others=$(timeout -s KILL 15 ros2 node list --no-daemon 2>/dev/null)
if [ -n "$others" ]; then
  echo "ERROR: domain $ROS_DOMAIN_ID already has nodes (pi_nav2_load.sh running?); set BENCH_DOMAIN:"
  echo "$others" | head -5; exit 1
fi
# Bringup (domain 31) may stay up: it cannot see domain 77, and its load then counts like on a real run.
pgrep -f "[r]os2_control_node" >/dev/null && echo "(bringup running in its own domain: load includes it)"
PLANNERS=${PLANNERS:-lattice navfn}
MAPS=${MAPS:-maze_empty_20261202 maze_boxes5_20261202}
PAIRS=${PAIRS:-30}

# Every background process starts under setsid: its own process group (pgid = $!), which stop_all signals as a
# whole, while Ctrl+C in the terminal reaches only this script and the plan_bench.py in front.
pids=()
stop_all() {
  for p in "${pids[@]}"; do kill -INT -- -"$p" 2>/dev/null; done
  for i in $(seq 1 50); do   # Nav2 can take launch's full INT -> 5 s -> TERM -> 5 s -> KILL
    alive=0; for p in "${pids[@]}"; do kill -0 -- -"$p" 2>/dev/null && alive=1; done
    [ $alive = 0 ] && break; sleep 0.5
  done
  for p in "${pids[@]}"; do kill -KILL -- -"$p" 2>/dev/null; done
  pids=()
}
trap 'stop_all; exit 130' INT TERM HUP PIPE
trap stop_all EXIT

# Each process also has a hard time limit, so nothing is left running if the ssh session drops.
T="setsid timeout --signal=INT --kill-after=20 600"
for P in $PLANNERS; do
  for M in $MAPS; do
    MAP=$HERE/../../maps/$M.yaml
    [ -f "$MAP" ] || { echo "ERROR: no $MAP"; exit 1; }
    tag=${P}_$M
    cat > "$W/map_$tag.launch.py" <<EOF
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode, Node
def generate_launch_description():
    return LaunchDescription([
        LifecycleNode(package='nav2_map_server', executable='map_server', name='map_server', namespace='',
                      autostart=True, parameters=[{'yaml_filename': '$MAP'}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'map', '--child-frame-id', 'odom']),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'odom', '--child-frame-id', 'base_link']),
    ])
EOF
    echo "== $P / $M"
    $T ros2 launch "$W/map_$tag.launch.py" > "$W/map_$tag.log" 2>&1 < /dev/null & pids+=($!)
    t0=$(date +%s)
    $T ros2 launch turtlebot3_manipulation_bringup slam_navigation.launch.py start_cartographer:=false planner:=$P \
      max_speed:=0.08 max_turn:=0.4 reverse:=false backup:=false > "$W/nav_$tag.log" 2>&1 < /dev/null & pids+=($!)
    for i in $(seq 1 120); do grep -q "Managed nodes are active" "$W/nav_$tag.log" && break; sleep 1; done
    if ! grep -q "Managed nodes are active" "$W/nav_$tag.log"; then
      echo "ERROR: Nav2 not active after 120 s:"; grep -aE "\[ERROR\]|\[FATAL\]" "$W/nav_$tag.log" | head -5
      stop_all; continue
    fi
    echo "Nav2 active after $(( $(date +%s) - t0 )) s"
    grep -aoE "Created global planner plugin [^ ]+ of type [^ ]+" "$W/nav_$tag.log" | head -1
    python3 "$HERE/plan_bench.py" "$MAP" --pairs "$PAIRS" --label "$P" --csv "$W/plan_bench.csv" | tee "$W/bench_$tag.txt"
    echo "temp: $(cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null)"
    grep -aE "\[ERROR\]|\[FATAL\]" "$W/nav_$tag.log" | sed -e "s/\x1b\[[0-9;]*m//g" | cut -c1-170 | sort | uniq -c \
      | sort -rn | head -5
    stop_all
  done
done
echo "== summary"; grep -h "^요약" "$W"/bench_*.txt
echo "per-plan rows: $W/plan_bench.csv (on $(hostname))"
