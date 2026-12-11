"""Find objects on the floor from wrist depth, then classify each crop with the weight-shared language path (A3).

Location comes from geometry (tools/floor_objects.py: floor plane removed, what sticks out = objects). Each object's
color crop (with margin, padded to a square) goes to the language path as one batch row; instead of generating text,
the next-token logits of the class words are compared (one forward pass, no format errors). Nothing is sent to the robot.

    source ~/waffle_mpx/src/tools/lyrical_env.bash && ROS_DOMAIN_ID=42 HF_HUB_OFFLINE=1 \\
        ~/.venvs/smolvla/bin/python learning/smolvla/floor_classify.py            # Enter = one shot, q = quit
"""
import argparse
import os
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import torch

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent), str(HERE.parents[1] / "tools")]
from common import ARM_DIM, SMOLVLM2_DIR, load_smolvla, tokenizer  # noqa: E402
from floor_objects import find_objects  # noqa: E402
from shape_fit import class_likelihood  # noqa: E402
from live_wrist import A3  # noqa: E402
from smolvla_branch import SmolVLABranch  # noqa: E402
from wrist_deproject import Receiver  # noqa: E402

CLASSES = ["can", "bottle", "carton"]
QUESTIONS = [  # probabilities of both are averaged (geometric mean); together they got 12/12 crops, incl. a crushed can
    "What is this object? Answer with one word: can, bottle, or carton.",
    "Is this an aluminum drink can (may be crushed), a plastic PET bottle, or a paper milk carton? "
    "Answer with one word: can, bottle, or carton.",
]


def square_crop(color_bgr, bbox, margin, size):
    """Crop bbox with a margin, pad to a square with gray, resize to (size_w, size_h). Returns RGB uint8."""
    h, w = color_bgr.shape[:2]
    x1, y1, x2, y2 = bbox
    mx, my = int((x2 - x1) * margin), int((y2 - y1) * margin)
    x1, y1, x2, y2 = max(0, x1 - mx), max(0, y1 - my), min(w, x2 + mx), min(h, y2 + my)
    c = color_bgr[y1:y2, x1:x2]
    s = max(c.shape[:2])
    sq = np.full((s, s, 3), 128, np.uint8)
    oy, ox = (s - c.shape[0]) // 2, (s - c.shape[1]) // 2
    sq[oy:oy + c.shape[0], ox:ox + c.shape[1]] = c
    return cv2.cvtColor(cv2.resize(sq, size, interpolation=cv2.INTER_LINEAR), cv2.COLOR_BGR2RGB)


def hide_occluders(color_bgr, objs, i):
    """Gray out the other objects (their image hull) in object i's crop: one standing in front of it, and one touching
    it side by side (a lying carton beside a red can was read as a can 0.6 from its crop, 2026-12-10)."""
    out = color_bgr
    for j, o in enumerate(objs):
        if j != i:
            if out is color_bgr:
                out = color_bgr.copy()
            cv2.fillConvexPoly(out, o["hull"], (128, 128, 128))
    return out


def class_token_ids(tk, classes):
    """First token of each class word, with and without a leading space (the answer follows 'Assistant:')."""
    ids = []
    for c in classes:
        ids.append(sorted({tk(v, add_special_tokens=False)["input_ids"][0] for v in (c, " " + c, c.capitalize(), " " + c.capitalize())}))
    return ids


def detector_args(a):
    return argparse.Namespace(min_height=a.min_height, max_range=1.5, ignore_bottom=a.ignore_bottom, step=4, edge_dz=0.02, group_m=0.03,
                              min_piece=30, min_pixels=300, edge_min_pixels=1500,
                              min_range=0.27, fit=True)   # 0.35 lost a can just ahead seen camera-down (0.36 m)


class FloorClassifier:
    """Floor objects (depth geometry) + class probabilities (language path on `policy`'s VLM, weights shared).

    `policy` can be any loaded SmolVLAPolicy whose VLM equals smolvla_base's: a fine-tuned VLA trained with
    train_expert_only keeps it bit-identical (center_v1: 345/345 VLM tensors), so the VLA itself can be passed."""

    def __init__(self, policy, image_key, classes=CLASSES, questions=None, margin=0.15, min_height=0.015,
                 ignore_bottom=0.0):
        self.policy, self.image_key, self.classes, self.margin = policy, image_key, list(classes), margin
        self.det = detector_args(argparse.Namespace(min_height=min_height, ignore_bottom=ignore_bottom))
        self.br = SmolVLABranch(policy, SMOLVLM2_DIR, A3)
        tk = tokenizer()
        self.h, self.w = policy.config.input_features[image_key].shape[1:]
        state = policy.config.input_features.get("observation.state")
        self.state_dim = state.shape[0] if state is not None else ARM_DIM
        self.qs = [tk([f"User: {t}<end_of_utterance>\nAssistant:"], return_tensors="pt") for t in (questions or QUESTIONS)]
        self.cls_ids = class_token_ids(tk, self.classes)

    @torch.no_grad()
    def classify_crops(self, crops):
        """RGB uint8 crops (any size; resized to the policy's image size) -> B x C class probabilities (VLM only)."""
        from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

        crops = [c if c.shape[:2] == (self.h, self.w) else cv2.resize(c, (self.w, self.h), interpolation=cv2.INTER_LINEAR)
                 for c in crops]
        imgs = torch.from_numpy(np.stack(crops)).permute(0, 3, 1, 2).float().div(255).cuda()
        B = len(crops)
        logp = 0
        for q in self.qs:
            batch = {OBS_LANGUAGE_TOKENS: q["input_ids"].expand(B, -1).cuda(),
                     OBS_LANGUAGE_ATTENTION_MASK: q["attention_mask"].bool().expand(B, -1).cuda(),
                     "observation.state": torch.zeros(B, self.state_dim, device="cuda"), self.image_key: imgs}
            logits = self.br.logits(batch).float()
            scores = torch.stack([logits[:, ids].max(1).values for ids in self.cls_ids], 1)  # B x C
            logp = logp + scores.log_softmax(1)
        torch.cuda.synchronize()
        return (logp / len(self.qs)).softmax(1).cpu().numpy()

    @torch.no_grad()
    def detect(self, color, depth, K, mask):
        t = time.perf_counter()
        objs, (n, d, ratio), _ = find_objects(color, depth, K, self.det, mask)
        res = dict(objs=objs, d=d, ratio=ratio, t_det=time.perf_counter() - t, t_cls=0.0, crops=[], probs=None)
        if not objs:
            return res
        crops = [square_crop(hide_occluders(color, objs, i), o["bbox"], self.margin, (self.w, self.h))
                 for i, o in enumerate(objs)]
        t = time.perf_counter()
        vlm = self.classify_crops(crops)
        res["t_cls"] = time.perf_counter() - t
        shape_L = np.array([[class_likelihood(o.get("fit"), self.classes)[c] for c in self.classes] for o in objs])
        probs = vlm * shape_L
        res.update(crops=crops, vlm=vlm, shape_L=shape_L, probs=probs / probs.sum(1, keepdims=True))
        return res

    def report(self, res, color, save_dir, k, echo=True):
        """Print the result lines (the format integ tools parse) and save crops + the annotated scene."""
        objs, img = res["objs"], color.copy()
        lines = []
        if not objs:
            lines.append(f"no objects (floor inliers {res['ratio']:.0%}, camera {res['d']:.2f} m above floor)")
        else:
            B = len(objs)
            lines.append(f"{B} object(s): detect {res['t_det']*1000:.0f} ms, classify {res['t_cls']*1000:.0f} ms (batch {B})")
            for i, (o, pr) in enumerate(zip(objs, res["probs"])):
                c = int(pr.argmax())
                label = f"{self.classes[c]} {pr[c]:.2f}" + (" partial" if o["touches_edge"] else "")
                lines.append(f"  [{i}] {label:<22} " + " ".join(f"{n}={v:.2f}" for n, v in zip(self.classes, pr))
                             + "  (vlm " + " ".join(f"{v:.2f}" for v in res["vlm"][i]) + ", shape "
                             + " ".join(f"{v:.1f}" for v in res["shape_L"][i]) + ")"
                             + f"  {o['shape']}  bbox {o['bbox']} xyz {o['xyz']}"
                             + f"  long_axis_camera {o['long_axis_camera']}")
                cv2.imwrite(str(save_dir / f"{k:03d}_{i}_{self.classes[c]}.jpg"), cv2.cvtColor(res["crops"][i], cv2.COLOR_RGB2BGR))
                x1, y1, x2, y2 = o["bbox"]
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 160, 255) if o["touches_edge"] else (0, 255, 0), 2)
                cv2.putText(img, f"[{i}] {label}", (x1, max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        cv2.imwrite(str(save_dir / f"{k:03d}_scene.jpg"), img)
        lines.append(f"  saved {save_dir}/{k:03d}_*.jpg")
        if echo:
            for line in lines:
                print(line, flush=True)
        return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--question", action="append", help="override the questions (repeat for several)")
    ap.add_argument("--classes", nargs="+", default=CLASSES)
    ap.add_argument("--margin", type=float, default=0.15)
    ap.add_argument("--min-height", type=float, default=0.015)
    ap.add_argument("--ignore-bottom", type=float, default=0.0)
    ap.add_argument("--save-dir", type=Path, default=HERE / "runs" / "floor_classify")
    ap.add_argument("--once", action="store_true")
    a = ap.parse_args()
    a.save_dir.mkdir(parents=True, exist_ok=True)

    p, keys = load_smolvla(n_cams=1)
    p.eval()
    fc = FloorClassifier(p, keys[0], a.classes, a.question, a.margin, a.min_height, a.ignore_bottom)

    rclpy.init()
    node = rclpy.create_node("floor_classify")
    rx = Receiver(node)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    while rx.latest()[2] is None or len(rx.depths) < rx.depths.maxlen:
        time.sleep(0.05)
    print("ready. Enter = detect + classify, q = quit. Nothing is sent to the robot.", flush=True)

    k = 0
    while True:
        if not a.once:
            try:
                if input("\n> ").strip().lower() == "q":
                    break
            except EOFError:
                break
        color, depth, K = rx.latest_stable()
        fc.report(fc.detect(color, depth, K, rx.mask), color, a.save_dir, k)
        k += 1
        if a.once:
            break
    fc.br.remove()
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
