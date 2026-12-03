#!/usr/bin/env bash
# Build libcumotion_check.so next to this script (needs ros-lyrical-cumotion-vendor and Eigen).
set -e
cd "$(dirname "$0")"
g++ -O2 -std=c++17 -shared -fPIC cumotion_check.cpp -o libcumotion_check.so \
  -I/opt/ros/lyrical/share/cumotion_vendor/cumotion/include -I/usr/include/eigen3 \
  -L/opt/ros/lyrical/lib -lcumotion -Wl,-rpath,/opt/ros/lyrical/lib
