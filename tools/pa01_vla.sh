#!/usr/bin/env bash
# pa01_vla.sh <mode>: bring up the robot Pi for the VLA trials (learning/smolvla/integ.sh) and pick the camera mode.
#
# tmux session "vla" on the Pi: bridge (OpenCR over TCP 5555, tools/ser_bridge.py), lidar (LDS-03 /scan),
# cam (RealSense, colour + aligned depth), mjpeg (VLA image stream :8080), throttle (10 Hz detection relay).
# Started when missing; cam / mjpeg / throttle are restarted for the mode. The tools are copied to ~/logicat_vla.
#
#   train  as the dataset was recorded (~/vla_dataset/HANDOFF.md): colour 30 fps auto exposure, MJPEG q90 every frame;
#          depth (detection only) crosses Wi-Fi through the 10 Hz relay           <- use this
#   relay  as train, but the MJPEG stream capped at 10 fps
#   c15    colour 15 fps, everything sent as is
#   exp    colour 15 fps, fixed exposure (2nd arg, 166 = 16.6 ms)
#
# PI (default 172.20.10.2) and DS (Fast DDS discovery server = this PC, default: the address that reaches the Pi).
# The PC runs the discovery server itself:  fastdds discovery -i 0 -p 11811
# The mode is written to learning/smolvla/runs/ (cam_mode, wrist_ns), read by integ.sh at start.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
STATE=$HERE/../learning/smolvla/runs
PI=${PI:-172.20.10.2}
DS=${DS:-$(ip -4 route get "$PI" | sed -n 's/.* src \([0-9.]*\).*/\1/p')}
SSH="ssh -o ConnectTimeout=5 -o HostKeyAlias=pa01.local -o BatchMode=yes pa01@$PI"
mode=$1; expo=${2:-166}; mjfps=0.0
case $mode in
  train) fps=30; extra=""; mj="";            ns=/camera/wrist_d435_lo; relay=1;;
  relay) fps=30; extra=""; mj="--max-fps 10"; mjfps=10.0; ns=/camera/wrist_d435_lo; relay=1;;
  c15)   fps=15; extra=""; mj="";            ns=/camera/wrist_d435;    relay=0;;
  exp)   fps=15; extra="rgb_camera.enable_auto_exposure:=false rgb_camera.exposure:=$expo"; mj=""
         ns=/camera/wrist_d435; relay=0; mode=exp$expo;;
  *) sed -n '2,20p' "$0"; exit 1;;
esac
[ -n "$DS" ] || { echo "cannot reach $PI"; exit 1; }
scp -q -o HostKeyAlias=pa01.local -o BatchMode=yes \
  "$HERE/ser_bridge.py" "$HERE/wrist_cam_mjpeg.py" "$HERE/wrist_cam_throttle.py" "pa01@$PI:/tmp/" 2>/dev/null || true
$SSH "mkdir -p ~/logicat_vla && mv /tmp/ser_bridge.py /tmp/wrist_cam_mjpeg.py /tmp/wrist_cam_throttle.py ~/logicat_vla/"
# C++ ports (logicat_pi_tools): built on the Pi in ~/logicat_vla/ws; the .py tools are used if the build fails.
$SSH "mkdir -p ~/logicat_vla/ws/src"
rsync -a --delete -e "ssh -o HostKeyAlias=pa01.local -o BatchMode=yes" "$HERE/../logicat_pi_tools/" "pa01@$PI:logicat_vla/ws/src/logicat_pi_tools/"
$SSH "source /opt/ros/*/setup.bash && cd ~/logicat_vla/ws && colcon build --packages-select logicat_pi_tools >build.log 2>&1" \
  || echo "pa01: logicat_pi_tools build failed (~/logicat_vla/ws/build.log): using the Python tools"
$SSH bash -s <<REMOTE
E='export ROS_DOMAIN_ID=42 ROS_DISCOVERY_SERVER=$DS:11811; source /opt/ros/*/setup.bash'
T=~/logicat_vla
B=~/logicat_vla/ws/install/logicat_pi_tools/lib/logicat_pi_tools
tmux has-session -t vla 2>/dev/null || tmux new-session -d -s vla -n bridge
win() { tmux list-windows -t vla -F '#W' | grep -qx "\$1"; }
if ! win bridge; then tmux new-window -d -t vla -n bridge; fi
if ! tmux capture-pane -p -t vla:bridge | grep -q "on tcp 5555"; then
  if [ -x \$B/ser_bridge ]; then tmux send-keys -t vla:bridge "\$B/ser_bridge /dev/ttyACM0 1000000 5555" Enter
  else tmux send-keys -t vla:bridge "python3 \$T/ser_bridge.py /dev/ttyACM0 1000000 5555" Enter; fi
fi
if ! win lidar; then
  tmux new-window -d -t vla -n lidar
  tmux send-keys -t vla:lidar "\$E; source ~/waffle_mpx/install/setup.bash; ros2 run coin_d4_driver single_coin_d4_node --ros-args --params-file ~/waffle_mpx/install/coin_d4_driver/share/coin_d4_driver/params/single_lidar_node.yaml -p port:=/dev/ttyUSB0" Enter
fi
for w in throttle mjpeg cam; do win \$w && tmux send-keys -t vla:\$w C-c; done; sleep 4
win throttle && tmux kill-window -t vla:throttle
win cam || tmux new-window -d -t vla -n cam
win mjpeg || tmux new-window -d -t vla -n mjpeg
tmux send-keys -t vla:cam "\$E; ros2 launch realsense2_camera rs_launch.py camera_namespace:=camera camera_name:=wrist_d435 align_depth.enable:=true enable_depth:=true rgb_camera.color_profile:=640,480,$fps depth_module.depth_profile:=640,480,15 $extra" Enter
sleep 10
# One JPEG encode per frame on the Pi: the driver encodes at q90 (as the dataset), mjpeg serves those bytes as they
# are and the throttle relays the same messages (before 2026-12-11 mjpeg re-encoded the raw frames a second time).
if [ -x \$B/wrist_cam_mjpeg ]; then MJ="\$B/wrist_cam_mjpeg --ros-args -p max_fps:=$mjfps"
else MJ="python3 \$T/wrist_cam_mjpeg.py --no-crosshair $mj --topic /camera/wrist_d435/color/image_raw/compressed"; fi
tmux send-keys -t vla:mjpeg "\$E; ros2 param set /camera/wrist_d435 camera.wrist_d435.color.image_raw.compressed.jpeg_quality 90; \$MJ" Enter
if [ $relay = 1 ]; then
  tmux new-window -d -t vla -n throttle
  if [ -x \$B/wrist_cam_throttle ]; then TH="\$B/wrist_cam_throttle --ros-args -p hz:=10.0"
  else TH="python3 \$T/wrist_cam_throttle.py --hz 10"; fi
  tmux send-keys -t vla:throttle "\$E; \$TH" Enter
fi
REMOTE
mkdir -p "$STATE"; echo "$mode" > "$STATE/cam_mode"; echo "$ns" > "$STATE/wrist_ns"
echo "pa01 ($PI): camera mode $mode (colour $fps fps, detection topics $ns), discovery server $DS:11811"
