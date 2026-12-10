#!/usr/bin/env bash
# Localization launcher for the robot computer (Raspberry Pi).
#
#   ./run.sh [-c config/robot.env] COMMAND
#
#   check         check ROS, packages, topics and the settings, change nothing
#   localize      turn off the wheel odom TF if needed, then start the localization (Ctrl+C stops it)
#   odom-tf-off   turn off the wheel controller's odom -> base_footprint TF on the running robot
set -u
KIT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONF="$KIT/config/robot.env"
if [ "${1:-}" = "-c" ]; then CONF="$2"; shift 2; fi
[ -f "$CONF" ] || CONF="$KIT/$CONF"
[ -f "$CONF" ] || { echo "settings file not found: $CONF"; exit 1; }
# shellcheck disable=SC1090
source "$CONF"
CMD="${1:-help}"

abs() { case "$1" in /*) echo "$1" ;; *) echo "$KIT/$1" ;; esac; }
say() { printf '\033[1;36m[run]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[run]\033[0m %s\n' "$*"; }
die() { printf '\033[1;31m[run]\033[0m %s\n' "$*"; exit 1; }
MAP_ABS=""
[ -n "${MAP:-}" ] && MAP_ABS="$(abs "${MAP/#\~/$HOME}")"
CTRL="${DIFF_DRIVE_CONTROLLER:-diff_drive_controller}"

# ---- ROS environment ---------------------------------------------------------------------------------------
set +u   # ROS setup files use unset variables
if ! command -v ros2 >/dev/null 2>&1; then
  for f in /opt/ros/*/setup.bash; do [ -f "$f" ] && source "$f" && break; done
fi
if [ -n "${WS_SETUP:-}" ] && [ -f "${WS_SETUP/#\~/$HOME}" ]; then source "${WS_SETUP/#\~/$HOME}"; fi
set -u
command -v ros2 >/dev/null 2>&1 || die "ros2 not found: source your ROS 2 setup.bash first"

topic_alive() {  # topic, seconds
  timeout "$2" ros2 topic echo --once "$1" --field header.stamp >/dev/null 2>&1
}
odom_tf_on() {  # is the wheel controller publishing odom -> base_footprint?
  local v
  v=$(timeout 8 ros2 param get "/$CTRL" enable_odom_tf 2>/dev/null | awk '{print $NF}')
  [ "$v" = "True" ] || [ "$v" = "true" ]
}

case "$CMD" in
  check)
    ok=1
    say "settings: $CONF"
    python3 -c "import numpy, yaml" 2>/dev/null && say "python: numpy yaml ok" || { warn "python: install python3-numpy python3-yaml"; ok=0; }
    for p in nav2_bringup nav2_amcl nav2_map_server nav2_collision_monitor nav2_lifecycle_manager; do
      ros2 pkg prefix "$p" >/dev/null 2>&1 || { warn "ROS package missing: $p (sudo apt install ros-\$ROS_DISTRO-${p//_/-})"; ok=0; }
    done
    if [ -z "$MAP_ABS" ]; then warn "MAP is not set in the settings file"; ok=0
    elif [ -f "$MAP_ABS" ]; then say "map: $MAP_ABS"
    else warn "map not found: $MAP_ABS"; ok=0; fi
    for t in /odom "${SCAN_TOPIC:-/scan}" "${IMU_TOPIC:-/imu}"; do
      if topic_alive "$t" 5; then say "topic $t: ok"; else warn "topic $t: no data (robot up? right topic name?)"; ok=0; fi
    done
    if odom_tf_on; then
      if [ "${ODOM_TF_OFF:-auto}" = "auto" ]; then say "wheel odom TF is on: localize will turn it off (ODOM_TF_OFF=auto)"
      else warn "wheel odom TF is on and ODOM_TF_OFF=no"; ok=0; fi
    else
      say "wheel odom TF: off (or controller not found)"
    fi
    if [ "$ok" = 1 ]; then say "check passed"; else warn "check found problems (see above)"; exit 1; fi
    ;;

  odom-tf-off)
    "$KIT/scripts/odom_tf_off.sh" "$CTRL"
    ;;

  localize)
    [ -n "$MAP_ABS" ] || die "set MAP in $CONF"
    [ -f "$MAP_ABS" ] || die "map not found: $MAP_ABS"
    # before imu_odom starts: restarting the wheel controller resets its odometry
    if odom_tf_on; then
      [ "${ODOM_TF_OFF:-auto}" = "auto" ] || die "the wheel controller still publishes odom -> base_footprint (set ODOM_TF_OFF=auto)"
      "$KIT/scripts/odom_tf_off.sh" "$CTRL" || die "could not turn off the wheel odom TF"
    fi
    say "keep the robot still for 3 s (gyro zero)"
    exec ros2 launch "$KIT/launch/localization.launch.py" "map:=$MAP_ABS" \
      "imu_topic:=${IMU_TOPIC:-/imu}" "gyro_axis:=${GYRO_AXIS:-z}" "yawcomp:=${YAWCOMP:-lidar}" \
      "yc_deskew:=${YC_DESKEW:-0}" "amcl_hz:=${AMCL_HZ:-}" "scan_topic:=${SCAN_TOPIC:-/scan}" \
      "footprint:=${FOOTPRINT:--0.205 0.125 -0.16 0.16}" \
      "start_x:=${START_X:-0}" "start_y:=${START_Y:-0}" "start_yaw:=${START_YAW:-0}"
    ;;

  help|-h|--help|*)
    sed -n '2,8p' "$0" | sed 's/^# \{0,1\}//'
    ;;
esac
