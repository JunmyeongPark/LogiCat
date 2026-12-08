#!/usr/bin/env bash
# Build realsense2_camera 4.59.2 with the bool-parameter fix into ~/rs_ws (run on the robot Pi).
#
# Why: the apt realsense2_camera 4.59.2 (ROS lyrical, Dec 2026) declares bool options such as
# depth_module.enable_auto_exposure with an integer range [0, 1]. Newer rclcpp rejects that, so the node stops
# with "Error starting device: depth_module.enable_auto_exposure" and publishes nothing. The patch skips the
# integer range for bool parameters. Remove ~/rs_ws once a fixed apt release is out.
#
# Use: bash tools/realsense/build_patched_realsense.sh
#      then before bringup:  source /opt/ros/lyrical/setup.bash && source ~/rs_ws/install/setup.bash
set -euo pipefail
TAG=4.59.2
PATCH="$(cd "$(dirname "$0")" && pwd)/realsense2_camera-${TAG}-bool-param-range.patch"
WS=~/rs_ws

source /opt/ros/lyrical/setup.bash
mkdir -p "$WS/src"
if [ ! -d "$WS/src/realsense-ros" ]; then
  git clone -q --depth 1 -b "$TAG" https://github.com/IntelRealSense/realsense-ros.git "$WS/src/realsense-ros"
fi
cd "$WS/src/realsense-ros"
if git apply --ignore-space-change --check "$PATCH" 2>/dev/null; then
  git apply --ignore-space-change "$PATCH"
else
  git apply --ignore-space-change --reverse --check "$PATCH" >/dev/null && echo "patch already applied"
fi
# Only the camera node: messages and description come from apt.
touch realsense2_camera_msgs/COLCON_IGNORE realsense2_description/COLCON_IGNORE realsense2_rgbd_plugin/COLCON_IGNORE
cd "$WS"
# Pi 4 (3.7 GB RAM): one package, two compile jobs, about 8 minutes.
MAKEFLAGS=-j2 colcon build --parallel-workers 1 --packages-select realsense2_camera \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
