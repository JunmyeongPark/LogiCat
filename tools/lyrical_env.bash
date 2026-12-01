# Source in Bash at build time or when opening a ROS terminal.
source /opt/ros/lyrical/setup.bash
# The repository root is the colcon workspace (packages live in src/). Set LOGICAT_WS to use another one.
_lc_ws="${LOGICAT_WS:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
if [[ -f "$_lc_ws/install/local_setup.bash" ]]; then
  source "$_lc_ws/install/local_setup.bash"
else
  echo "lyrical_env: $_lc_ws/install/local_setup.bash 가 없습니다. $_lc_ws 에서 colcon build를 먼저 실행하세요." >&2
fi
unset _lc_ws
