"""A2: feed the real robot's /joint_states and wrist camera to SmolVLA. Nothing is sent to the robot.

State = joint1..4 (rad), gripper_left_joint (m), picked by name because /joint_states lists joints in its own
order (gripper first, wheels last). Each step prints the state it used, the age of the joint and image messages,
the received image rate and the inference latency, so the input can be checked against `ros2 topic echo /joint_states`.

    export ROS_DOMAIN_ID=28 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/cyclonedds_logicat.xml
    source tools/lyrical_env.bash
    HF_HUB_OFFLINE=1 ~/vla/lerobot/.venv/bin/python learning/smolvla/live_ros.py --n 20

shortcut: loads smolvla_base (no can-trained checkpoint on this PC yet), so the actions are meaningless; a
fine-tuned checkpoint must get the wrist image under observation.images.camera1 (train.sh --rename_map).
"""
import argparse
import sys
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from actions import JOINTS  # noqa: E402  joint1..4, gripper_left_joint: the dataset's observation.state order


def state_from_joint_states(names, positions):
    """observation.state in dataset order; KeyError if a joint is missing."""
    pos = dict(zip(names, positions))
    return np.array([pos[j] for j in JOINTS], np.float32)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", default="pick up the can")
    ap.add_argument("--n", type=int, default=20, help="number of inferences")
    ap.add_argument("--period", type=float, default=0.5, help="seconds between inferences")
    ap.add_argument("--image-topic", default="/camera/color/image_raw/compressed")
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
        print(f"[{k:02d}] state {np.round(state, 4).tolist()}  joint_states stamp {jm.header.stamp.sec}.{jm.header.stamp.nanosec:09d}"
              f" age {(now - tj) * 1000:.0f} ms | image {bgr.shape[1]}x{bgr.shape[0]} age {(now - ti) * 1000:.0f} ms"
              f" {fps:.1f} fps | infer {lat[-1] * 1000:.0f} ms, chunk {tuple(chunk.shape)} (not sent)", flush=True)

    l = np.array(lat[1:] or lat) * 1000
    print(f"done: {a.n} inferences, latency median {np.median(l):.0f} ms p95 {np.percentile(l, 95):.0f} ms (first excluded)")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
