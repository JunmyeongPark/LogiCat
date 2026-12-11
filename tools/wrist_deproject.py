"""Receive the wrist D435 color + aligned depth over ROS compressed topics and back-project image points to 3D.

Runs on the PC. Color (`/compressed`, JPEG) and aligned depth (`/compressedDepth`, 16-bit PNG) are paired by
header stamp with message_filters; a point (u, v) in 0..1000 normalized image coordinates (the format the
language path will output) becomes X, Y, Z in camera_color_optical_frame using the median depth of a small
window around it.

    source ~/waffle_mpx/src/tools/lyrical_env.bash && ROS_DOMAIN_ID=42 python3 tools/wrist_deproject.py          # click to query
    ... python3 tools/wrist_deproject.py --once 500 500                                                          # print one point and exit
"""
import argparse
import os
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage

NS = os.environ.get("WRIST_NS", "/camera/wrist_d435")   # /camera/wrist_d435_lo: 10 Hz relay (wrist_cam_throttle.py)


def decode_color(msg):
    return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)


def decode_depth(msg):
    """compressedDepth for 16UC1 is a 12-byte config header followed by a 16-bit PNG (values in mm)."""
    return cv2.imdecode(np.frombuffer(msg.data[12:], np.uint8), cv2.IMREAD_UNCHANGED)


def deproject(depth_mm, K, u, v, win=7):
    """Pixel (u, v) -> (X, Y, Z) in metres, camera optical frame. None if no valid depth near the point."""
    h, w = depth_mm.shape
    r = win // 2
    patch = depth_mm[max(0, v - r):min(h, v + r + 1), max(0, u - r):min(w, u + r + 1)].astype(np.float32)
    patch = patch[patch > 0]
    if patch.size == 0:
        return None
    z = float(np.median(patch)) / 1000.0
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    return ((u - cx) * z / fx, (v - cy) * z / fy, z)


def norm_to_px(un, vn, w, h):
    """0..1000 normalized coordinates -> integer pixel."""
    return min(w - 1, int(round(un / 1000 * w))), min(h - 1, int(round(vn / 1000 * h)))


JAW_MASK = Path(__file__).resolve().parent / os.environ.get("WRIST_JAW_MASK", "wrist_jaw_mask.png")   # wrist_jaw_mask_open.png: gripper open
MASK_GRAY = 128


class Receiver:
    """Latest synced (color BGR, depth mm, K). Pixels in the robot mask (gripper jaw etc., tools/make_jaw_mask.py)
    are removed from both images: color set to gray, depth set to 0 (invalid). Pass mask_path=None for raw frames."""

    def __init__(self, node, mask_path=JAW_MASK):
        self.mask = cv2.imread(str(mask_path), cv2.IMREAD_GRAYSCALE) > 0 if mask_path and Path(mask_path).exists() else None
        self.lock = threading.Lock()
        self.color = self.depth = self.K = None
        self.depths = deque(maxlen=5)
        node.create_subscription(CameraInfo, f"{NS}/color/camera_info", self.on_info, qos_profile_sensor_data)
        c = message_filters.Subscriber(node, CompressedImage, f"{NS}/color/image_raw/compressed",
                                       qos_profile=qos_profile_sensor_data)
        d = message_filters.Subscriber(node, CompressedImage, f"{NS}/aligned_depth_to_color/image_raw/compressedDepth",
                                       qos_profile=qos_profile_sensor_data)
        self.sync = message_filters.ApproximateTimeSynchronizer([c, d], queue_size=10, slop=0.02)
        self.sync.registerCallback(self.on_pair)

    def on_info(self, msg):
        self.K = list(msg.k)

    def on_pair(self, c, d):
        color, depth = decode_color(c), decode_depth(d)
        if self.mask is not None and self.mask.shape == depth.shape:
            color[self.mask] = MASK_GRAY
            depth[self.mask] = 0
        with self.lock:
            self.color, self.depth = color, depth
            self.depths.append(depth)

    def latest(self):
        with self.lock:
            return self.color, self.depth, self.K

    def latest_stable(self, n=5, min_valid=3):
        """Latest color with the per-pixel median of the last n depth frames; pixels valid in fewer than min_valid
        frames become 0. Flickering depth noise (stereo shadow edges, specular spots) drops out."""
        with self.lock:
            color, K, ds = self.color, self.K, list(self.depths)[-n:]
        D = np.stack(ds).astype(np.float32)
        valid = D > 0
        D[~valid] = np.nan
        med = np.nan_to_num(np.nanmedian(D, axis=0), nan=0.0)
        med[valid.sum(0) < min(min_valid, len(ds))] = 0
        return color, med.astype(np.uint16), K


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--once", nargs=2, type=float, metavar=("U", "V"), help="normalized 0..1000 point; print and exit")
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("wrist_deproject")
    rx = Receiver(node)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    while rx.latest()[2] is None or rx.latest()[0] is None:
        time.sleep(0.05)

    if a.once:
        color, depth, K = rx.latest()
        h, w = depth.shape
        u, v = norm_to_px(*a.once, w, h)
        p = deproject(depth, K, u, v)
        print(f"pixel ({u}, {v}) -> " + ("no depth" if p is None else "X %.3f Y %.3f Z %.3f m" % p), flush=True)
        os._exit(0)  # rclpy.shutdown() while the spin thread runs can abort the process

    click = {"pt": None}
    cv2.namedWindow("wrist")
    cv2.setMouseCallback("wrist", lambda e, x, y, *_: click.update(pt=(x, y)) if e == cv2.EVENT_LBUTTONDOWN else None)
    while True:
        color, depth, K = rx.latest()
        img = color.copy()
        if click["pt"]:
            u, v = click["pt"]
            p = deproject(depth, K, u, v)
            cv2.circle(img, (u, v), 5, (0, 0, 255), 2)
            txt = "no depth" if p is None else "X %.3f Y %.3f Z %.3f m" % p
            cv2.putText(img, txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        cv2.imshow("wrist", img)
        if cv2.waitKey(30) in (27, ord("q")):
            break
    os._exit(0)


if __name__ == "__main__":
    main()
