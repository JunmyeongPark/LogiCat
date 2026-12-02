"""Build the wrist-camera mask of the robot's own parts (gripper jaw, chassis edge) seen in the observation pose.

The jaw is fixed to the camera (same link), so for a fixed gripper state it always covers the same pixels. The floor has
no black, so the mask is: dark pixels (V < 40, or V < 80 with low saturation) connected to the bottom image border,
closed and dilated. Run with the gripper CLOSED (ID 15 at -573 ticks, the observation-pose state) and nothing dark touching the jaw.

    source ~/waffle_mpx/src/tools/lyrical_env.bash && ROS_DOMAIN_ID=42 python3 tools/make_jaw_mask.py

Writes tools/wrist_jaw_mask.png (255 = robot, removed from RGB and depth by wrist_deproject.Receiver) and a preview.
"""
import argparse
import os
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
MASK_PATH = HERE / "wrist_jaw_mask.png"


def jaw_mask(color_bgr, v_black=40, v_dark=80, s_dark=70, close=15, grow=7):
    hsv = cv2.cvtColor(color_bgr, cv2.COLOR_BGR2HSV)
    V, S = hsv[..., 2], hsv[..., 1]
    dark = ((V < v_black) | ((V < v_dark) & (S < s_dark))).astype(np.uint8)  # very dark pixels have noisy saturation
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    _, lab = cv2.connectedComponents(dark)
    m = np.isin(lab, [l for l in np.unique(lab[-1]) if l > 0]).astype(np.uint8)  # touching the bottom border
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((close, close), np.uint8))
    return cv2.dilate(m, np.ones((grow, grow), np.uint8)) > 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", type=Path, default=MASK_PATH)
    a = ap.parse_args()
    import rclpy
    sys.path.insert(0, str(HERE))
    from wrist_deproject import Receiver

    rclpy.init()
    node = rclpy.create_node("make_jaw_mask")
    rx = Receiver(node, mask_path=None)  # raw frames
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    while rx.latest()[0] is None:
        time.sleep(0.05)
    color = rx.latest()[0]
    m = jaw_mask(color)
    cv2.imwrite(str(a.out), m.astype(np.uint8) * 255)
    vis = color.copy()
    vis[m] = (0.4 * vis[m] + [0, 0, 150]).astype(np.uint8)
    cv2.imwrite(str(a.out.with_name(a.out.stem + "_preview.jpg")), vis)
    print(f"mask {m.mean():.1%} of the image -> {a.out}", flush=True)
    os._exit(0)


if __name__ == "__main__":
    main()
