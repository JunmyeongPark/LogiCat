#!/bin/sh
# Install the teleop shell commands into ~/.local/bin (run on the PC with the follower OpenCR, and on the leader Pi).
#   relaxarm / holdarm   arm torque off / on where it stands        (tools/arm_torque.py)
#   armpair              calibrate / match / show follower vs leader (tools/arm_pair.py)
#   armdash              follower dashboard with this setup's defaults (learning/teleop/leader_follower.py)
#
#   sh tools/install_teleop_commands.sh [CAMERA_URL]
# CAMERA_URL defaults to the pa01 wrist MJPEG stream; armdash extra args still override everything.
set -eu
REPO=$(cd "$(dirname "$0")/.." && pwd)
CAM=${1:-http://10.2.150.66:8080/stream}
BIN="$HOME/.local/bin"
mkdir -p "$BIN"

for c in relax hold; do
  printf '#!/bin/sh\nexec python3 %s/tools/arm_torque.py %s "$@"\n' "$REPO" "$c" > "$BIN/${c}arm"
done
printf '#!/bin/sh\nexec python3 %s/tools/arm_pair.py "$@"\n' "$REPO" > "$BIN/armpair"
cat > "$BIN/armdash" <<EOF
#!/bin/sh
# Follower dashboard. Extra args override, e.g. armdash --out ~/teleop_data/approach2 --task "approach the bottle"
exec python3 $REPO/learning/teleop/leader_follower.py follower --robot team --port /dev/ttyACM0 \\
  --camera-url $CAM --out "\$HOME/teleop_data/approach1" --task "approach the can" "\$@"
EOF
chmod +x "$BIN/relaxarm" "$BIN/holdarm" "$BIN/armpair" "$BIN/armdash"
case ":$PATH:" in *":$BIN:"*) ;; *) echo "add to PATH: export PATH=$BIN:\$PATH" ;; esac
echo "installed relaxarm holdarm armpair armdash -> $BIN"
