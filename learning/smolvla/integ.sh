#!/usr/bin/env bash
# integ.sh: detection + VLA pick trials on the real arm (one process keeps the VLA loaded; its VLM also classifies).
#
# Each trial: detection pose, gripper closed -> floor detection (depth + VLM class, size and LiDAR checks; a partial
# object gets a second look) -> you choose class + pose -> joint1 to it + gripper open -> VLA (joint1 held, given as
# relative, goals every 20 ms) -> grip -> back to the start pose holding it -> s / f / d -> gripper opens.
#
# Before: the Pi is up (tools/pa01_vla.sh train) and this PC runs the discovery server (fastdds discovery -i 0 -p 11811).
#   learning/smolvla/integ.sh                    # center_v1 15k
#   MODEL=name=/path/to/pretrained_model learning/smolvla/integ.sh
# Results: ~/vla_dataset/experiments/results.csv (scenario integ_<camera mode>_i5r_<pose>_<class>),
# detection logs and scene images: learning/smolvla/runs/integ/<date_time>/
HERE=$(cd "$(dirname "$0")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
PI=${PI:-172.20.10.2}
MODEL=${MODEL:-center15k=$HOME/vla_dataset/runs/center_v1_1209_1642/checkpoints/015000/pretrained_model}
cd "$ROOT"
source ~/waffle_mpx/src/tools/lyrical_env.bash
[ -f "$HERE/runs/cam_mode" ] || { echo "run tools/pa01_vla.sh train first"; exit 1; }
mode=$(cat "$HERE/runs/cam_mode")
export ROS_DOMAIN_ID=42 ROS_DISCOVERY_SERVER=127.0.0.1:11811 HF_HUB_OFFLINE=1 WRIST_NS=$(cat "$HERE/runs/wrist_ns")
echo "camera mode: $mode"
exec ~/.venvs/smolvla/bin/python learning/smolvla/robot_run.py --model "$MODEL" --detect --interp 5 --read-every 3 --j1-relative \
  --scenario "integ_${mode}_i5r" --robot mine --port "socket://$PI:5555" --camera-url "http://$PI:8080/stream" \
  --start-pose 0.0 -0.446 -1.072 1.985 --grip --no-rest --return-after-grip --trials 1000
