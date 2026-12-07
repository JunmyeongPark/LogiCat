"""Find objects on the floor from wrist depth, then classify each crop with the weight-shared language path (A3).

Location comes from geometry (tools/floor_objects.py: floor plane removed, what sticks out = objects). Each object's
color crop (with margin, padded to a square) goes to the language path as one batch row; instead of generating text,
the next-token logits of the class words are compared (one forward pass, no format errors). Nothing is sent to the robot.

    source ~/waffle_mpx/src/tools/lyrical_env.bash && ROS_DOMAIN_ID=42 HF_HUB_OFFLINE=1 \\
        ~/.venvs/smolvla/bin/python learning/smolvla/floor_classify.py            # Enter = one shot, q = quit

With --apply (plan step A1) the nearest object's class sets the gripper Goal Current on the bringup node
(`gripper_goal_current` parameter, feat/gripper-current driver) and prints the SmolVLA task sentence. Nothing moves.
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
from smolvla_branch import SmolVLABranch, material_to_task  # noqa: E402
from wrist_deproject import Receiver  # noqa: E402

CLASSES = ["can", "bottle", "carton"]
QUESTIONS = [  # probabilities of both are averaged (geometric mean); together they got 12/12 crops, incl. a crushed can
    "What is this object? Answer with one word: can, bottle, or carton.",
    "Is this an aluminum drink can (may be crushed), a plastic PET bottle, or a paper milk carton? "
    "Answer with one word: can, bottle, or carton.",
]


GOAL_CURRENT = {"can": 90, "bottle": 90, "carton": 60}  # raw (1 raw = 2.69 mA), docs/gripper-grasp-test on feat/gripper-current
GRIPPER_NODE = "/turtlebot3manipulationsystem"


def pick_target(objs, probs, classes, min_prob):
    """Nearest object and its class. Returns (index, class or None, reason); class None = do not apply anything.
    shortcut: nearest object = target, until the planning master sends which object to pick (D9)."""
    if not objs:
        return None, None, "no objects"
    i = min(range(len(objs)), key=lambda k: float(np.linalg.norm(objs[k]["xyz"])))
    c = int(np.argmax(probs[i]))
    if objs[i]["shape"] == "unknown shape":
        return i, None, "unknown shape"
    if probs[i][c] < min_prob:
        return i, None, f"low probability {classes[c]} {probs[i][c]:.2f} < {min_prob:.2f}"
    return i, classes[c], "ok"


def set_goal_current(node, client, raw, timeout=3.0):
    """Set gripper_goal_current on the bringup node. Returns 'ok' or why it failed (the driver rejects 0..300 outside)."""
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters

    if not client.wait_for_service(timeout_sec=timeout):
        return f"service {GRIPPER_NODE}/set_parameters not found (bringup running? same ROS_DOMAIN_ID?)"
    req = SetParameters.Request(parameters=[Parameter(
        name="gripper_goal_current", value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=raw))])
    fut = client.call_async(req)
    t_end = time.time() + timeout
    while not fut.done() and time.time() < t_end:  # the node is spun by another thread
        time.sleep(0.01)
    if not fut.done():
        return "no reply"
    r = fut.result().results[0]
    return "ok" if r.successful else f"rejected: {r.reason}"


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
    """Gray out other objects that are nearer to the camera than object i (their image hull), so a can standing in
    front of a carton does not end up in the carton's crop."""
    out = color_bgr
    for j, o in enumerate(objs):
        if j != i and o["xyz"][2] < objs[i]["xyz"][2] - 0.01:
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
                              min_range=0.35, fit=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--question", action="append", help="override the questions (repeat for several)")
    ap.add_argument("--classes", nargs="+", default=CLASSES)
    ap.add_argument("--margin", type=float, default=0.15)
    ap.add_argument("--min-height", type=float, default=0.015)
    ap.add_argument("--ignore-bottom", type=float, default=0.0)
    ap.add_argument("--save-dir", type=Path, default=HERE / "runs" / "floor_classify")
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--apply", action="store_true", help="set the gripper Goal Current for the nearest object (A1)")
    ap.add_argument("--min-prob", type=float, default=0.8, help="below this, --apply sets nothing")
    a = ap.parse_args()
    a.save_dir.mkdir(parents=True, exist_ok=True)

    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS

    p, keys = load_smolvla(n_cams=1)
    p.eval()
    br = SmolVLABranch(p, SMOLVLM2_DIR, A3)
    tk = tokenizer()
    h, w = p.config.input_features[keys[0]].shape[1:]
    qs = [tk([f"User: {t}<end_of_utterance>\nAssistant:"], return_tensors="pt") for t in (a.question or QUESTIONS)]
    cls_ids = class_token_ids(tk, a.classes)

    rclpy.init()
    node = rclpy.create_node("floor_classify")
    rx = Receiver(node)
    if a.apply:
        from rcl_interfaces.srv import SetParameters
        gripper_cli = node.create_client(SetParameters, f"{GRIPPER_NODE}/set_parameters")
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    while rx.latest()[2] is None or len(rx.depths) < rx.depths.maxlen:
        time.sleep(0.05)
    print("ready. Enter = detect + classify, q = quit. "
          + ("--apply: sets the gripper Goal Current only (no motion)." if a.apply else "Nothing is sent to the robot."), flush=True)

    k = 0
    while True:
        if not a.once:
            try:
                if input("\n> ").strip().lower() == "q":
                    break
            except EOFError:
                break
        color, depth, K = rx.latest_stable()
        t = time.perf_counter()
        objs, (n, d, ratio), _ = find_objects(color, depth, K, detector_args(a), rx.mask)
        t_det = time.perf_counter() - t
        img = color.copy()
        probs = []
        if not objs:
            print(f"no objects (floor inliers {ratio:.0%}, camera {d:.2f} m above floor)")
        else:
            crops = [square_crop(hide_occluders(color, objs, i), o["bbox"], a.margin, (w, h)) for i, o in enumerate(objs)]
            imgs = torch.from_numpy(np.stack(crops)).permute(0, 3, 1, 2).float().div(255).cuda()
            B = len(objs)
            torch.cuda.synchronize()
            t = time.perf_counter()
            logp = 0
            for q in qs:
                batch = {OBS_LANGUAGE_TOKENS: q["input_ids"].expand(B, -1).cuda(),
                         OBS_LANGUAGE_ATTENTION_MASK: q["attention_mask"].bool().expand(B, -1).cuda(),
                         "observation.state": torch.zeros(B, ARM_DIM, device="cuda"), keys[0]: imgs}
                logits = br.logits(batch).float()
                scores = torch.stack([logits[:, ids].max(1).values for ids in cls_ids], 1)  # B x C
                logp = logp + scores.log_softmax(1)
            torch.cuda.synchronize()
            t_cls = time.perf_counter() - t
            vlm = (logp / len(qs)).softmax(1).cpu().numpy()
            shape_L = np.array([[class_likelihood(o.get("fit"), a.classes)[c] for c in a.classes] for o in objs])
            probs = vlm * shape_L
            probs = probs / probs.sum(1, keepdims=True)
            print(f"{B} object(s): detect {t_det*1000:.0f} ms, classify {t_cls*1000:.0f} ms (batch {B})")
            for i, (o, pr) in enumerate(zip(objs, probs)):
                c = int(pr.argmax())
                label = f"{a.classes[c]} {pr[c]:.2f}" + (" partial" if o["touches_edge"] else "")
                print(f"  [{i}] {label:<22} " + " ".join(f"{n}={v:.2f}" for n, v in zip(a.classes, pr))
                      + "  (vlm " + " ".join(f"{v:.2f}" for v in vlm[i]) + ", shape " + " ".join(f"{v:.1f}" for v in shape_L[i]) + ")"
                      + f"  {o['shape']}  bbox {o['bbox']} xyz {o['xyz']}"
                      + f"  long_axis_camera {o['long_axis_camera']}")
                cv2.imwrite(str(a.save_dir / f"{k:03d}_{i}_{a.classes[c]}.jpg"), cv2.cvtColor(crops[i], cv2.COLOR_RGB2BGR))
                x1, y1, x2, y2 = o["bbox"]
                cv2.rectangle(img, (x1, y1), (x2, y2), (0, 160, 255) if o["touches_edge"] else (0, 255, 0), 2)
                cv2.putText(img, f"[{i}] {label}", (x1, max(15, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
        i, cls, why = pick_target(objs, probs, a.classes, a.min_prob)
        if cls is None:
            print(f"  target: none applied ({why})" + (f", object [{i}]" if i is not None else ""))
        else:
            raw = GOAL_CURRENT[cls]
            res = set_goal_current(node, gripper_cli, raw) if a.apply else "not sent (no --apply)"
            print(f"  target [{i}] {cls}: goal current {raw} raw -> {res}; task \"{material_to_task(cls)}\"", flush=True)
        cv2.imwrite(str(a.save_dir / f"{k:03d}_scene.jpg"), img)
        print(f"  saved {a.save_dir}/{k:03d}_*.jpg", flush=True)
        k += 1
        if a.once:
            break
    br.remove()
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
