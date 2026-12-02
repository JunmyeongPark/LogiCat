#!/usr/bin/env bash
# Generation comparison + layer analysis for one image and question.
#   learning/smolvla/run_probe.sh IMAGE "question"
# Results: learning/smolvla/runs/<image name>/
set -euo pipefail
if [ $# -ne 2 ]; then
  echo "usage: $0 IMAGE \"question\"" >&2
  exit 1
fi
cd "$(dirname "$0")/../.."
PY=~/.venvs/smolvla/bin/python
OUT="learning/smolvla/runs/$(basename "${1%.*}")"
mkdir -p "$OUT"
export HF_HUB_OFFLINE=1 PYTHONWARNINGS=ignore
echo "== 생성 비교 (이미지 형식 x 앞쪽 설정)"
$PY learning/smolvla/probe_formats.py "$1" "$2" --out "$OUT/probe-formats.json" 2>&1 | grep -E "^(original|smolvla)"
for f in smolvla_special original; do
  echo "== 층별 분석: $f"
  $PY learning/smolvla/analyze_layers.py "$1" "$2" --format "$f" --out "$OUT/analyze-layers-$f.json" 2>&1 | grep -A20 "^format="
done
echo "결과: $OUT"
