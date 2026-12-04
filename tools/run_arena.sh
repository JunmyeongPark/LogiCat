#!/usr/bin/env bash
# 현재 저장소 URDF를 변환하고 Isaac 실험 창을 연다.
set -eo pipefail
arena_repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
arena_python="${ISAAC_SIM_PYTHON:-$HOME/env_isaacsim62/bin/python}"
if [[ ! -x "$arena_python" ]]; then
  echo 'Isaac Python을 찾을 수 없습니다. ISAAC_SIM_PYTHON에 설치 경로를 지정하세요.' >&2
  exit 1
fi
source /opt/ros/lyrical/setup.bash
python3 "$arena_repo/tools/export_urdf.py" "$arena_repo/simulation/arena_robot/waffle.urdf" --repo-description
"$arena_python" "$arena_repo/sim/build_view_robot.py" "$arena_repo/simulation/arena_robot/waffle.urdf" --output "$arena_repo/simulation/arena_robot"
exec "$arena_python" "$arena_repo/sim/view_arena_scan.py" "$@"
