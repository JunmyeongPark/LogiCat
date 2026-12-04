#!/bin/bash
# Stop a real-robot Auto SLAM run: stop explore_lite, then cancel every Nav2 NavigateToPose goal so the
# controller stops commanding (the velocity smoother ramps to zero; diff_drive brakes 0.5 s after the last
# command). Bringup, Nav2 and Cartographer keep running. Run on the Pi:  bash real_estop.sh
source /opt/ros/lyrical/setup.bash; source ~/LogiCat/install/setup.bash
export ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=${PC_IP:-10.2.150.180}
pkill -INT -f "[l]ib/explore_lite/explore" && echo "explore_lite: SIGINT sent"
# Zero goal id and zero stamp = cancel all goals (action_msgs/srv/CancelGoal).
timeout 8 ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}" | tail -2
