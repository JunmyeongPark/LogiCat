#!/bin/bash
# Mission sim in RViz (2026-12-11 setup): mission_flow_world.py p3_random on ROS domain 88 (localhost only) with
# RViz (sim.rviz), world_markers.py (objects with their class, frontier, explored area, target path) and
# collide_watch.py (footprint contacts with walls/boxes, summary on exit).
# Runs this repo's code and build (colcon build --symlink-install at the repo root first); parameters are
# config/mission.yaml. Extra arguments go to mission_flow_world.py, e.g.
#
#   logicat_mission/test/rviz/sim_rviz.sh --seed 7936 --no-route
#   logicat_mission/test/rviz/sim_rviz.sh --seed 7936 --no-route --param grid.rotate_padding=0.22
#
# ROS_SETUP: ROS setup script (default /opt/ros/lyrical/setup.bash).
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../../.." && pwd)
source "${ROS_SETUP:-/opt/ros/lyrical/setup.bash}"
source "$REPO/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-88} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
cd "$REPO/logicat_mission/test"
rviz2 -d "$HERE/sim.rviz" > /dev/null 2>&1 &
RVIZ=$!
python3 "$HERE/world_markers.py" &
MK=$!
python3 "$HERE/collide_watch.py" &
CW=$!
python3 mission_flow_world.py --scenario p3_random --hold "$@"
kill -INT $CW; sleep 1
kill $RVIZ $MK 2>/dev/null
