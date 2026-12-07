"""Convert sim/can_teacher.py episodes to a LeRobot dataset for SmolVLA fine-tuning (LeRobot venv).

Features (per frame, fps from the teacher run):
  observation.images.wrist   video 480 x 640 x 3   wrist D435 colour, what the policy sees
  observation.state          float32 (5,)          joint1..4 (rad), gripper_left_joint (m)
  action                     float32 (5,)          commanded joint targets, same order/units
  (--arm-only: joint1..4 only, (4,). Leader-follower episodes store only joints 1-4 and need it; sim episodes are
   cut to their first 4 columns, so both kinds can be merged.)
  task                       str                   instruction sentence

Only successful teacher episodes are kept unless --keep-failed. Several teacher runs can be merged.

    HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/to_lerobot.py \
        ~/waffle_mpx/learning_runs/logicat-data/can-v1 --root ~/waffle_mpx/learning_runs/logicat-data/can-v1-lerobot
"""
import argparse
import json
import shutil
from pathlib import Path

import numpy as np
from PIL import Image

JOINTS = ["joint1", "joint2", "joint3", "joint4", "gripper_left_joint"]
WRIST_KEY = "observation.images.wrist"


def episodes(run_dirs, keep_failed):
    for run in run_dirs:
        for ep in sorted((run / "episodes").glob("ep_*")):
            meta_path = ep / "meta.json"
            if not meta_path.exists() or not (ep / "data.npz").exists():
                continue
            meta = json.loads(meta_path.read_text())
            if meta["success"] or keep_failed:
                yield ep, meta


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", type=Path, nargs="+", help="sim/can_teacher.py output directories")
    ap.add_argument("--root", type=Path, required=True, help="dataset directory to create")
    ap.add_argument("--repo-id", default="logicat/can_pick_wrist_sim")
    ap.add_argument("--task", help="override the instruction stored with each episode")
    ap.add_argument("--keep-failed", action="store_true")
    ap.add_argument("--arm-only", action="store_true",
                    help="joint1..4 only (approach VLA, gripper outside the policy); required for teleop episodes")
    ap.add_argument("--overwrite", action="store_true")
    a = ap.parse_args()

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    eps = list(episodes(a.runs, a.keep_failed))
    if not eps:
        raise SystemExit("no episodes found")
    fps = eps[0][1]["fps"]
    if any(m["fps"] != fps for _, m in eps):
        raise SystemExit("runs use different fps")
    if a.root.exists():
        if not a.overwrite:
            raise SystemExit(f"{a.root} exists (use --overwrite)")
        shutil.rmtree(a.root)
    joints = JOINTS[:4] if a.arm_only else JOINTS
    h, w = np.asarray(Image.open(next((eps[0][0] / "rgb").glob("*.jpg")))).shape[:2]
    features = {
        WRIST_KEY: {"dtype": "video", "shape": (h, w, 3), "names": ["height", "width", "channels"]},
        "observation.state": {"dtype": "float32", "shape": (len(joints),), "names": joints},
        "action": {"dtype": "float32", "shape": (len(joints),), "names": joints},
    }
    ds = LeRobotDataset.create(repo_id=a.repo_id, fps=int(round(fps)), features=features, root=a.root,
                               robot_type="turtlebot3_manipulation_wrist_d435", use_videos=True)
    index = []
    for n, (ep, meta) in enumerate(eps):
        d = np.load(ep / "data.npz")
        state, action = d["state"].astype(np.float32), d["action"].astype(np.float32)
        if state.shape[1] < len(joints):
            raise SystemExit(f"{ep}: {state.shape[1]} joints stored, use --arm-only")
        state, action = state[:, :len(joints)], action[:, :len(joints)]
        frames = sorted((ep / "rgb").glob("*.jpg"))
        if len(frames) != len(state):
            raise SystemExit(f"{ep}: {len(frames)} frames but {len(state)} states")
        task = a.task or meta["task"]
        for k, f in enumerate(frames):
            ds.add_frame({WRIST_KEY: np.asarray(Image.open(f).convert("RGB")),
                          "observation.state": state[k], "action": action[k], "task": task})
        ds.save_episode()
        index.append(dict(dataset_episode=n, source=str(ep), frames=len(frames), success=meta["success"],
                          can_start=meta.get("can_start"), label=meta.get("label")))
        print(f"episode {n}: {ep.parent.parent.name}/{ep.name} {len(frames)} frames", flush=True)
    ds.finalize()
    (a.root / "logicat_sources.json").write_text(json.dumps(dict(runs=[str(r) for r in a.runs], episodes=index),
                                                           indent=1))
    print(f"wrote {len(eps)} episodes, {sum(i['frames'] for i in index)} frames to {a.root}")


if __name__ == "__main__":
    main()
