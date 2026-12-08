#!/bin/bash
# Record the raw inputs of a real-robot Auto SLAM run, for offline post-processing (1 cm map: re-run
# Cartographer on the bag with cartographer_offline_node and rasterise every scan along the optimised
# trajectory with cartographer_assets_writer). Run on the PC next to Cartographer, after the Pi bringup
# (its /tf_static is latched and recorded) and before exploration starts. Stop with Ctrl+C or
# kill -INT <pid>: the recorder closes the bag cleanly on SIGINT.
#
#   bash record_slam_bag.sh [NAME [EXTRA_TOPIC ...]]   ->  <workspace>/simulation/records/YYYY-MM-DD/<KIND>/bags/NAME
#   KIND is $RECORD_KIND (default autoslam_real). Navigation tests add the velocity chain, e.g.
#   RECORD_KIND=nav_real bash record_slam_bag.sh obst1 /cmd_vel_nav /cmd_vel_smoothed /cmd_vel \
#     /collision_monitor_state /plan /goal_pose
#
# Topics: /scan /odom /tf /tf_static (what Cartographer reads; /tf also carries its live map->odom) and
# /battery_state (discharge curve). Roughly 3 MB per minute. Uses ROS_DOMAIN_ID (default 31: our robot) and
# ROS_STATIC_PEERS (default: our Pi's current address from windforce08-rbp4.local; other robots set both; the router's DHCP
# changes it, e.g. 10.2.150.217 on 2026-12-01, 10.2.150.188 on 2026-12-02) from the environment.
source /opt/ros/lyrical/setup.bash   # before set -u: the setup script reads unset variables
set -u
# This file is <workspace>/src/tools/dev/record_slam_bag.sh (the repository is the workspace's src/).
WS=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
NAME=${1:-run_$(date +%H%M%S)}
shift || true
EXTRA=("$@")
OUT=$WS/simulation/records/$(date +%F)/${RECORD_KIND:-autoslam_real}/bags/$NAME
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-31}
if [ -z "${ROS_STATIC_PEERS:-}" ]; then
  ROS_STATIC_PEERS=$(getent hosts windforce08-rbp4.local | awk '{print $1; exit}')
  if [ -z "$ROS_STATIC_PEERS" ]; then
    echo "cannot resolve windforce08-rbp4.local; set ROS_STATIC_PEERS to the Pi's address" >&2
    exit 1
  fi
fi
export ROS_STATIC_PEERS
if [ -e "$OUT" ]; then
  echo "already exists: $OUT" >&2
  exit 1
fi
# The inputs must already be flowing; otherwise the bag silently stays empty.
for t in /scan /odom; do
  if ! timeout 15 ros2 topic echo --once "$t" --field header.stamp > /dev/null 2>&1; then
    echo "no $t on domain $ROS_DOMAIN_ID (static peers '$ROS_STATIC_PEERS'); is the bringup running?" >&2
    exit 1
  fi
done
mkdir -p "$(dirname "$OUT")"
echo "recording to $OUT  (Ctrl+C to stop)"
exec ros2 bag record -o "$OUT" --topics /scan /odom /tf /tf_static /battery_state "${EXTRA[@]}"
