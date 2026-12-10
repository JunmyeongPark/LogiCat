#!/usr/bin/env bash
# Turn off diff_drive_controller's odom -> base_footprint TF on a running robot (no restart, no file edit).
# The controller reads enable_odom_tf only when it is configured, so: inactive -> unconfigured -> set -> active.
set -e
C=${1:-diff_drive_controller}
cur=$(ros2 param get /$C enable_odom_tf 2>/dev/null | awk '{print $NF}')
if [ "$cur" = "False" ] || [ "$cur" = "false" ]; then echo "[odom_tf] $C enable_odom_tf is already false"; exit 0; fi
echo "[odom_tf] $C: enable_odom_tf=$cur -> false (controller is restarted, wheels stop for ~1 s)"
ros2 control set_controller_state $C inactive >/dev/null
ros2 control set_controller_state $C unconfigured >/dev/null
ros2 param set /$C enable_odom_tf false >/dev/null
ros2 control set_controller_state $C inactive >/dev/null
ros2 control set_controller_state $C active >/dev/null
echo "[odom_tf] done: $(ros2 param get /$C enable_odom_tf)"
