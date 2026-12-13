#!/bin/bash
# Stop the wheels of the real robot: stop explore_lite, then cancel every goal of the Nav2 actions that drive the base:
# NavigateToPose / NavigateThroughPoses (Auto SLAM) and FollowPath, BackUp, Spin, DriveOnHeading (the mission calls
# these directly). The controller then stops commanding (the velocity smoother ramps to zero; diff_drive brakes 0.5 s
# after the last command). Bringup, Nav2 and Cartographer keep running.
# A running mission sends new goals: stop it from the PC first (ros2 topic pub --once /estop std_msgs/msg/Empty, which
# also switches the wheel controller off). This script is for when the PC cannot.
#
# Run on the Pi:  LOGICAT_DOMAIN=<domain> PC_IP=<PC address> LOGICAT_WS=<Pi workspace> bash real_estop.sh
# The defaults are our robot's (domain 31, PC 192.168.50.10 on the robot LAN since 2026-12-12; before that
# 10.2.150.180 on the school Wi-Fi, ~/LogiCat).
# Other robots set the three variables.
# ROS_DOMAIN_ID is not read on purpose: a .bashrc of another workspace may have set it to another domain.
WS=${LOGICAT_WS:-$HOME/LogiCat}
source /opt/ros/lyrical/setup.bash; source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=${LOGICAT_DOMAIN:-31} ROS_STATIC_PEERS=${PC_IP:-192.168.50.10}
echo "real_estop: ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_STATIC_PEERS=$ROS_STATIC_PEERS workspace=$WS"
pkill -INT -f "[l]ib/explore_lite/explore" && echo "explore_lite: SIGINT sent"
# Zero goal id and zero stamp = cancel all goals (action_msgs/srv/CancelGoal). All at once: one call can take seconds.
cancel() {
  local r
  r=$(timeout 8 ros2 service call "/$1/_action/cancel_goal" action_msgs/srv/CancelGoal "{}" 2>&1)
  if [[ $r == *"CancelGoal_Response("* ]]; then
    echo "$1: cancelled $(grep "CancelGoal_Response(" <<<"$r" | grep -o "GoalInfo(" | wc -l) goal(s)"
  else
    echo "$1: no answer in 8 s (server not running?)"
  fi
}
for action in navigate_to_pose navigate_through_poses follow_path backup spin drive_on_heading; do
  cancel "$action" &
done
wait
