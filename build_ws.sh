#!/usr/bin/env bash
# Build this worktree's ROS packages into its own build/ install/ (gitignored), so the shared ~/logicat_ws is untouched.
#   ./build_ws.sh logicat_interfaces logicat_perception ...
set -e
cd "$(dirname "$0")"
source ~/waffle_mpx/src/tools/lyrical_env.bash
export PATH=/usr/bin:$PATH   # the system python (3.12, ROS lyrical), not a uv / venv one
colcon build --symlink-install --packages-select "$@" --cmake-args -DBUILD_TESTING=OFF -DPython3_EXECUTABLE=/usr/bin/python3
