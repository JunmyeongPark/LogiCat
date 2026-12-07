"""A2/A3: feed the real robot's /joint_states and wrist camera to SmolVLA; shadow-check its output. Nothing is sent
to the arm controllers.

State = joint1..4 (rad), gripper_left_joint (m), picked by name because /joint_states lists joints in its own
order (gripper first, wheels last). Each step prints the state it used, the age of the joint and image messages,
the received image rate and the inference latency, so the input can be checked against `ros2 topic echo /joint_states`.

    export ROS_DOMAIN_ID=28 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/cyclonedds_logicat.xml
    source tools/lyrical_env.bash
    HF_HUB_OFFLINE=1 ~/vla/lerobot/.venv/bin/python learning/smolvla/live_ros.py --n 20

A3 shadow (--shadow LOG.jsonl): every predicted chunk (50 x joint1..4, gripper) is checked against the URDF joint
limits, NaN, and the cuMotion sphere model (self and floor collision, isaac_ros/cumotion_check), published as a
JointTrajectory on /learning/predicted_action (no controller listens), and logged one JSON line per inference.

shortcut: loads smolvla_base (no can-trained checkpoint on this PC yet), so the actions are meaningless; a
fine-tuned checkpoint must get the wrist image under observation.images.camera1 (train.sh --rename_map).
"""
import argparse
import json
import re
import sys
import xml.etree.ElementTree as ET
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from actions import JOINTS  # noqa: E402  joint1..4, gripper_left_joint: the dataset's observation.state order

URDF = Path.home() / ".cache/logicat/planner/waffle.urdf"  # tools/export_urdf.py output, same limits as the driver


def state_from_joint_states(names, positions):
    """observation.state in dataset order; KeyError if a joint is missing."""
    pos = dict(zip(names, positions))
    return np.array([pos[j] for j in JOINTS], np.float32)


def urdf_limits(path, joints=JOINTS):
    """(lower, upper) arrays for `joints` from a URDF file."""
    lim = {j.get("name"): j.find("limit") for j in ET.parse(path).getroot().iter("joint")}
    return (np.array([float(lim[j].get("lower")) for j in joints]), np.array([float(lim[j].get("upper")) for j in joints]))


def check_chunk(chunk, lower, upper):
    """Per-step flags for a (steps x 5) action chunk: NaN, and which joints are outside [lower, upper]."""
    nan = ~np.isfinite(chunk).all(axis=1)
    out = (chunk < lower) | (chunk > upper)
    return nan, out


def gripper_ticks(meters, lower, upper, span):
    """Driver mapping: closing ticks from fully open (0 = open, span = closed) before and after its clamp to
    [lower, upper] m (opencr.cpp set_gripper_position)."""
    raw = (upper - np.asarray(meters)) / (upper - lower) * span
    return raw, np.clip(raw, 0, span)


def driver_gripper_span(xacro=HERE.parents[1] / "turtlebot3_manipulation_description/ros2_control/"
                        "turtlebot3_manipulation_system.ros2_control.xacro"):
    """|closed - open| gripper ticks set for the driver on the mine robot (docs/gripper-grasp-test)."""
    text = Path(xacro).read_text()
    # The value is a xacro expression whose first number is the mine robot's tick.
    tick = {k: int(re.search(r"\d+", text.split(f'name="dxl_gripper_{k}_tick">')[1].split("<")[0]).group())
            for k in ("open", "closed")}
    return abs(tick["closed"] - tick["open"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", default="pick up the can")
    ap.add_argument("--n", type=int, default=20, help="number of inferences")
    ap.add_argument("--period", type=float, default=0.5, help="seconds between inferences")
    ap.add_argument("--image-topic", default="/camera/color/image_raw/compressed")
    ap.add_argument("--shadow", type=Path, help="A3: check each chunk and append a JSON line per inference here")
    a = ap.parse_args()

    import rclpy
    import torch
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, JointState
    from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS
    from common import load_smolvla, tokenizer

    p, keys = load_smolvla(n_cams=1)
    p.eval()
    h, w = p.config.input_features[keys[0]].shape[1:]
    tt = tokenizer()([a.task + "\n"], padding="max_length", padding_side="right",
                     max_length=p.config.tokenizer_max_length, truncation=True, return_tensors="pt")

    rclpy.init()
    node = rclpy.create_node("logicat_live_ros")
    last = {}
    img_times = deque(maxlen=60)

    def on_joints(m):
        last["joints"] = (time.monotonic(), m)

    def on_image(m):
        img_times.append(time.monotonic())
        last["image"] = (time.monotonic(), m)

    node.create_subscription(JointState, "/joint_states", on_joints, 10)
    if a.shadow:
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
        sys.path.insert(0, str(HERE.parents[1] / "isaac_ros" / "cumotion_check"))
        from cumotion_check import CollisionChecker
        lower, upper = urdf_limits(URDF)
        span = driver_gripper_span()
        cc = CollisionChecker()
        pred_pub = node.create_publisher(JointTrajectory, "/learning/predicted_action", 1)
        a.shadow.parent.mkdir(parents=True, exist_ok=True)
        log = a.shadow.open("a")
        stats = {"steps": 0, "nan": 0, "out": 0, "self": 0, "floor": 0, "g_open": 0, "g_closed": 0}
    node.create_subscription(CompressedImage, a.image_topic, on_image, qos_profile_sensor_data)
    print(f"waiting for /joint_states and {a.image_topic} ...", flush=True)
    while rclpy.ok() and len(last) < 2:
        rclpy.spin_once(node, timeout_sec=0.1)

    lat = []
    for k in range(a.n):
        t_end = time.monotonic() + a.period
        while time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.02)
        now = time.monotonic()
        tj, jm = last["joints"]
        ti, im = last["image"]
        state = state_from_joint_states(jm.name, jm.position)
        bgr = cv2.imdecode(np.frombuffer(im.data, np.uint8), cv2.IMREAD_COLOR)
        rgb = cv2.resize(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), (w, h))
        batch = {OBS_LANGUAGE_TOKENS: tt["input_ids"].cuda(), OBS_LANGUAGE_ATTENTION_MASK: tt["attention_mask"].bool().cuda(),
                 "observation.state": torch.from_numpy(state)[None].cuda(),
                 keys[0]: torch.from_numpy(rgb).permute(2, 0, 1)[None].float().div(255).cuda()}
        torch.cuda.synchronize()
        t = time.perf_counter()
        with torch.no_grad():
            chunk = p.predict_action_chunk(batch)
        torch.cuda.synchronize()
        lat.append(time.perf_counter() - t)
        recent = [x for x in img_times if now - x <= 2.0]
        fps = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 1 and recent[-1] > recent[0] else 0.0
        if a.shadow:
            act = chunk[0].float().cpu().numpy().astype(np.float64)
            nan, out = check_chunk(act, lower, upper)
            col = cc.check(np.nan_to_num(act[:, :4]))
            traj = JointTrajectory(joint_names=list(JOINTS))
            for i, row in enumerate(act):
                pt = JointTrajectoryPoint(positions=row.tolist())
                pt.time_from_start.sec, pt.time_from_start.nanosec = divmod((i + 1) * 100_000_000, 10**9)  # 10 fps
                traj.points.append(pt)
            pred_pub.publish(traj)
            rec = {"k": k, "t": time.time(), "infer_ms": lat[-1] * 1000, "state": state.tolist(), "task": a.task,
                   "nan_steps": int(nan.sum()), "out_steps": int(out.any(axis=1).sum()),
                   "out_by_joint": out.sum(axis=0).tolist(), "self_steps": int(col["self"].sum()),
                   "floor_steps": int(col["floor"].sum()), "min_floor_dist": float(col["floor_dist"].min()),
                   "first": act[0].tolist(), "min": act.min(0).tolist(), "max": act.max(0).tolist(),
                   "gripper": act[:, 4].tolist()}
            g_raw, _ = gripper_ticks(act[:, 4], lower[4], upper[4], span)
            g_open, g_closed = int((g_raw < 0).sum()), int((g_raw > span).sum())
            rec.update(gripper_raw_ticks_min=float(g_raw.min()), gripper_raw_ticks_max=float(g_raw.max()),
                       gripper_clamped_open=g_open, gripper_clamped_closed=g_closed)
            log.write(json.dumps(rec) + "\n")
            log.flush()
            n = len(act)
            stats["steps"] += n
            for key, v in (("nan", nan.sum()), ("out", out.any(axis=1).sum()), ("self", col["self"].sum()),
                           ("floor", col["floor"].sum()), ("g_open", g_open), ("g_closed", g_closed)):
                stats[key] += int(v)
            print(f"     shadow: out-of-limit {rec['out_steps']}/{n} (by joint {rec['out_by_joint']}), NaN "
                  f"{rec['nan_steps']}, self {rec['self_steps']}, floor {rec['floor_steps']}, "
                  f"arm-floor min {rec['min_floor_dist']:+.3f} m | gripper closing ticks {g_raw.min():.0f}..{g_raw.max():.0f}"
                  f" (driver 0..{span}): clamped to open {g_open}, to closed {g_closed}", flush=True)
        print(f"[{k:02d}] state {np.round(state, 4).tolist()}  joint_states stamp {jm.header.stamp.sec}.{jm.header.stamp.nanosec:09d}"
              f" age {(now - tj) * 1000:.0f} ms | image {bgr.shape[1]}x{bgr.shape[0]} age {(now - ti) * 1000:.0f} ms"
              f" {fps:.1f} fps | infer {lat[-1] * 1000:.0f} ms, chunk {tuple(chunk.shape)} (not sent)", flush=True)

    l = np.array(lat[1:] or lat) * 1000
    print(f"done: {a.n} inferences, latency median {np.median(l):.0f} ms p95 {np.percentile(l, 95):.0f} ms (first excluded)")
    if a.shadow:
        s = stats
        print(f"shadow: {s['steps']} steps, out-of-limit {s['out'] / s['steps']:.1%}, NaN {s['nan']}, "
              f"self collision {s['self'] / s['steps']:.1%}, floor collision {s['floor'] / s['steps']:.1%}, gripper "
              f"clamped to fully open {s['g_open'] / s['steps']:.1%} / fully closed {s['g_closed'] / s['steps']:.1%}"
              f" -> {a.shadow}")
        log.close()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
