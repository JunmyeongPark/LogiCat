"""Offline comparison of approach policies on recorded episodes (no robot).

For every episode and every `--every` frames t, the policy sees the recorded image and state at t and predicts an
action chunk; it is compared with the recorded (teleop) actions from t on. Teacher-forced: it measures how well the
policy imitates the demonstrations, not closed-loop success (use robot_run.py for that).

Metrics per model (rad, joints 1-4 mean unless noted):
  h1     |pred[0] - act[t]|                       next 0.1 s target
  h10    mean |pred[0:10] - act[t:t+10]|          next 1 s
  end0   |pred[k] - act[k]| at k = min(chunk, N)-1 from t = 0: where the first chunk ends up (open loop)
  endj2  same, joint2 only (reach / height)

    HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/eval_offline.py \
        --model real=~/vla_dataset/runs/real_v1_1206_2338 --model mix=... --model sim=... \
        --episodes ~/vla_dataset/eval/* --out ~/vla_dataset/runs/eval_offline
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
from vla_policy import VLAPolicy  # noqa: E402


def load_episodes(dirs):
    for d in dirs:
        d = Path(d).expanduser()
        for ep in sorted((d / "episodes").glob("ep_*")):
            if (ep / "data.npz").exists() and (ep / "meta.json").exists():
                yield d.name, ep


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", action="append", required=True, help="name=path (repeat)")
    ap.add_argument("--episodes", nargs="+", required=True, help="scenario folders that contain episodes/")
    ap.add_argument("--every", type=int, default=10, help="query every N frames")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    eps = list(load_episodes(a.episodes))
    print(f"{len(eps)} episodes", flush=True)

    rows = []
    for spec in a.model:
        name, path = spec.split("=", 1)
        pol = VLAPolicy(path)
        print(f"model {name}: {pol.dir}", flush=True)
        lat = []
        for scen, ep in eps:
            meta = json.loads((ep / "meta.json").read_text())
            z = np.load(ep / "data.npz")
            st, act = z["state"][:, :4], z["action"][:, :4]
            frames = sorted((ep / "rgb").glob("*.jpg"))
            n = len(act)
            for t in range(0, n, a.every):
                rgb = np.asarray(Image.open(frames[t]).convert("RGB"))
                pred = pol.chunk(rgb, st[t], meta["task"])
                lat.append(pol.last_ms)
                k = min(len(pred), n - t)
                err = np.abs(pred[:k] - act[t:t + k])
                r = dict(model=name, scenario=scen, episode=ep.name, t=t, frames=n,
                         h1=float(err[0].mean()), h10=float(err[:10].mean()))
                if t == 0:
                    r["end0"] = float(err[k - 1].mean())
                    r["endj2"] = float(err[k - 1, 1])
                    r["end_pred"] = np.round(pred[k - 1], 3).tolist()
                    r["end_true"] = np.round(act[k - 1], 3).tolist()
                rows.append(r)
        print(f"  {name}: median latency {np.median(lat):.0f} ms", flush=True)
        del pol

    with open(a.out / "rows.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=sorted({k for r in rows for k in r}))
        w.writeheader()
        w.writerows(rows)

    def summary(key):
        out = defaultdict(lambda: defaultdict(list))
        for r in rows:
            if key in r:
                out[r["model"]][r["scenario"]].append(r[key])
        return out

    models = [s.split("=", 1)[0] for s in a.model]
    lines = ["# 오프라인 평가 (녹화된 평가 에피소드, teacher-forced)", "",
             f"에피소드 {len(eps)}개, {a.every}프레임마다 질의. 값은 rad, 작을수록 좋음.", "",
             "| 모델 | h1 (0.1초 뒤) | h10 (1초 평균) | end0 (첫 묶음 끝) | endj2 (관절2) |", "|---|---|---|---|---|"]
    S = {k: summary(k) for k in ("h1", "h10", "end0", "endj2")}
    for m in models:
        vals = [np.mean([v for vs in S[k][m].values() for v in vs]) for k in ("h1", "h10", "end0", "endj2")]
        lines.append(f"| {m} | " + " | ".join(f"{v:.3f}" for v in vals) + " |")
    lines += ["", "## 시나리오별 h10", "", "| 시나리오 | " + " | ".join(models) + " |", "|---|" + "---|" * len(models)]
    for scen in sorted({r["scenario"] for r in rows}):
        lines.append(f"| {scen} | " + " | ".join(f"{np.mean(S['h10'][m][scen]):.3f}" for m in models) + " |")
    (a.out / "report.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
