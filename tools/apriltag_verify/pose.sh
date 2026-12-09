# usage: pose.sh look|up  -> move the arm to bin_look_pose or the raised-wrist pose (joint4 -0.15)
case $1 in look) j4=0.3;; up) j4=-0.15;; *) exit 1;; esac
timeout 30 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory "{trajectory: {joint_names: [joint1, joint2, joint3, joint4], points: [{positions: [0.0, -1.0, 0.7, $j4], time_from_start: {sec: 3}}]}}" 2>&1 | grep -q SUCCEEDED || { echo "arm move failed"; exit 1; }
