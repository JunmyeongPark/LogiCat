#!/usr/bin/env bash
# Localization launcher for the robot computer (Raspberry Pi).
#
#   ./run.sh [-c config/robot.env] COMMAND
#
#   check         check ROS, packages, topics and the settings, change nothing
#   localize      turn off the wheel odom TF if needed, then start the localization (Ctrl+C stops it)
#   odom-tf-off   turn off the wheel controller's odom -> base_footprint TF on the running robot
#   start-pose    (localization running) fit the scan to the map and give that pose to AMCL; options go to
#                 tools/start_pose_fit.py: --pick=N, --near=X,Y[,R], --dry-run. START_FIT=1 (default) runs it after
#                 localize, within START_RADIUS of START_X/Y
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

# C++ helpers of logicat_localization (IMPL=cpp, default): one process each instead of the Python ros2 CLI, which
# takes ~4 s per call on a Pi 4. Found through AMENT_PREFIX_PATH (no `ros2 pkg prefix` call).
LOC_BIN=""
if [ "${IMPL:-cpp}" = "cpp" ]; then
  IFS=: read -ra _prefixes <<< "${AMENT_PREFIX_PATH:-}"
  for _p in "${_prefixes[@]}"; do
    [ -x "$_p/lib/logicat_localization/start_pose_fit" ] && { LOC_BIN="$_p/lib/logicat_localization"; break; }
  done
fi
topics_alive() {  # seconds topic... : one line per topic, status 0 when all delivered
  if [ -n "$LOC_BIN" ]; then "$LOC_BIN/wait_topics" --timeout "$1" "${@:2}"; return; fi
  local t bad=0
  for t in "${@:2}"; do
    if timeout "$1" ros2 topic echo --once "$t" --field header.stamp >/dev/null 2>&1; then echo "$t ok"
    else echo "$t no data"; bad=1; fi
  done
  return $bad
}
odom_tf_on() {  # is the wheel controller publishing odom -> base_footprint?
  if [ -n "$LOC_BIN" ]; then "$LOC_BIN/odom_tf_off" --check "$CTRL" 2>/dev/null; return; fi
  local v
  v=$(timeout 8 ros2 param get "/$CTRL" enable_odom_tf 2>/dev/null | awk '{print $NF}')
  [ "$v" = "True" ] || [ "$v" = "true" ]
}
odom_tf_off() {
  if [ -n "$LOC_BIN" ]; then "$LOC_BIN/odom_tf_off" "$CTRL"; else "$KIT/scripts/odom_tf_off.sh" "$CTRL"; fi
}
start_pose_fit() {
  if [ -n "$LOC_BIN" ]; then "$LOC_BIN/start_pose_fit" "$@"; else python3 "$KIT/tools/start_pose_fit.py" "$@"; fi
}

case "$CMD" in
  check)
    ok=1
    say "settings: $CONF"
    python3 -c "import numpy, yaml" 2>/dev/null && say "python: numpy yaml ok" || { warn "python: install python3-numpy python3-yaml"; ok=0; }
    if [ "${IMPL:-cpp}" = "cpp" ]; then
      ros2 pkg prefix logicat_localization >/dev/null 2>&1 && say "C++ helpers: logicat_localization ok" || \
        { warn "C++ helpers missing: colcon build --packages-select logicat_localization, source the workspace (or IMPL=python)"; ok=0; }
    fi
    for p in nav2_amcl nav2_map_server nav2_collision_monitor nav2_lifecycle_manager; do
      ros2 pkg prefix "$p" >/dev/null 2>&1 || { warn "ROS package missing: $p (sudo apt install ros-\$ROS_DISTRO-${p//_/-})"; ok=0; }
    done
    if [ -z "$MAP_ABS" ]; then warn "MAP is not set in the settings file"; ok=0
    elif [ -f "$MAP_ABS" ]; then say "map: $MAP_ABS"
    else warn "map not found: $MAP_ABS"; ok=0; fi
    while read -r t st; do
      if [ "$st" = ok ]; then say "topic $t: ok"; else warn "topic $t: no data (robot up? right topic name?)"; ok=0; fi
    done < <(topics_alive 5 /odom "${SCAN_TOPIC:-/scan}" "${IMU_TOPIC:-/imu}")
    if odom_tf_on; then
      if [ "${ODOM_TF_OFF:-auto}" = "auto" ]; then say "wheel odom TF is on: localize will turn it off (ODOM_TF_OFF=auto)"
      else warn "wheel odom TF is on and ODOM_TF_OFF=no"; ok=0; fi
    else
      say "wheel odom TF: off (or controller not found)"
    fi
    if [ "$ok" = 1 ]; then say "check passed"; else warn "check found problems (see above)"; exit 1; fi
    ;;

  odom-tf-off)
    odom_tf_off
    ;;

  localize)
    [ -n "$MAP_ABS" ] || die "set MAP in $CONF"
    [ -f "$MAP_ABS" ] || die "map not found: $MAP_ABS"
    # before imu_odom starts: restarting the wheel controller resets its odometry
    if odom_tf_on; then
      [ "${ODOM_TF_OFF:-auto}" = "auto" ] || die "the wheel controller still publishes odom -> base_footprint (set ODOM_TF_OFF=auto)"
      odom_tf_off || die "could not turn off the wheel odom TF"
    fi
    say "keep the robot still for 3 s (gyro zero)"
    LAUNCH_ARGS=("map:=$MAP_ABS" \
      "imu_topic:=${IMU_TOPIC:-/imu}" "gyro_axis:=${GYRO_AXIS:-z}" "yawcomp:=${YAWCOMP:-lidar}" \
      "yc_deskew:=${YC_DESKEW:-0}" "amcl_hz:=${AMCL_HZ:-motion}" "impl:=${IMPL:-cpp}" "scan_topic:=${SCAN_TOPIC:-/scan}" \
      "footprint:=${FOOTPRINT:--0.205 0.125 -0.16 0.16}" \
      "start_x:=${START_X:-0}" "start_y:=${START_Y:-0}" "start_yaw:=${START_YAW:-0}" "flip_guard:=${FLIP_GUARD:-false}" \
      "amcl_alpha:=${AMCL_ALPHA:-yaml}" "flip_max_xy:=${FLIP_MAX_XY:-0.25}" "flip_max_yaw_deg:=${FLIP_MAX_YAW:-25}" \
      "flip_confirm:=${FLIP_CONFIRM:-2}")
    if [ "${START_FIT:-1}" = "1" ]; then
      # START_X/Y/YAW only seed AMCL; then the scan fit finds where the robot really stands (start-pose)
      # A background job of a script starts with SIGINT ignored; launch then never stops on Ctrl+C (nor on the
      # trap below), and SIGTERM makes it exit without its nodes, which stay as orphans (2026-12-11). Reset SIGINT
      # to the default before exec, so launch shuts its nodes down on SIGINT as in the foreground.
      python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])' \
        ros2 launch "$KIT/launch/localization.launch.py" "${LAUNCH_ARGS[@]}" &
      LAUNCH_PID=$!
      trap 'kill -INT $LAUNCH_PID 2>/dev/null; wait $LAUNCH_PID; exit 0' INT TERM
      # no fixed delay (was 8 s): start_pose_fit itself waits for /map, the scan and AMCL's TF
      say "start pose from the scan (START_FIT=1)"
      # only around the start (the start zone): the mirror pose of a symmetric arena is never taken
      start_pose_fit --wait=40 "--near=${START_X:-0},${START_Y:-0},${START_RADIUS:-0.7}" || \
        warn "start pose not set: ./run.sh start-pose --pick=N (or --near=X,Y), or RViz 2D Pose Estimate"
      wait $LAUNCH_PID
      exit $?
    fi
    exec ros2 launch "$KIT/launch/localization.launch.py" "map:=$MAP_ABS" \
      "imu_topic:=${IMU_TOPIC:-/imu}" "gyro_axis:=${GYRO_AXIS:-z}" "yawcomp:=${YAWCOMP:-lidar}" \
      "yc_deskew:=${YC_DESKEW:-0}" "amcl_hz:=${AMCL_HZ:-motion}" "impl:=${IMPL:-cpp}" "scan_topic:=${SCAN_TOPIC:-/scan}" \
      "footprint:=${FOOTPRINT:--0.205 0.125 -0.16 0.16}" \
      "start_x:=${START_X:-0}" "start_y:=${START_Y:-0}" "start_yaw:=${START_YAW:-0}" "flip_guard:=${FLIP_GUARD:-false}" \
      "amcl_alpha:=${AMCL_ALPHA:-yaml}" "flip_max_xy:=${FLIP_MAX_XY:-0.25}" "flip_max_yaw_deg:=${FLIP_MAX_YAW:-25}" \
      "flip_confirm:=${FLIP_CONFIRM:-2}"
    ;;

  start-pose)
    shift
    start_pose_fit "$@"
    ;;

  help|-h|--help|*)
    sed -n '2,11p' "$0" | sed 's/^# \{0,1\}//'
    ;;
esac
