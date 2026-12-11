#!/usr/bin/env python3
"""Measure coverage.view_polygon (logicat_mission/config/mission.yaml) on the robot: the floor the wrist camera really
sees for detection, in the camera ground frame (forward, left) [m] from the camera's foot on the floor.

Put the arm in arm.observe_pose with the gripper closed (as while driving) on an empty floor, then run with the
bringup camera up (robot.launch.py camera:=true). A floor cell counts as seen when, in the median of `--frames` depth
frames, most of its pixels have depth, lie outside the jaw mask (logicat_perception/config/wrist_jaw_mask.png, dilated
as detect uses it), are at least `--min-range` deep (logicat_perception floor.py min_range) and within `--max-range`.

    python3 tools/measure_view_polygon.py [--frames 10] [--out view_polygon.png]
"""
import argparse
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "logicat_perception"))
from logicat_perception.floor import DEFAULTS, fit_plane, points_from_depth  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--depth", default="/camera/aligned_depth_to_color/image_raw/compressedDepth")
    ap.add_argument("--info", default="/camera/color/camera_info")
    ap.add_argument("--mask", default=str(REPO / "logicat_perception/config/wrist_jaw_mask.png"))
    ap.add_argument("--frames", type=int, default=10)
    ap.add_argument("--min-range", type=float, default=DEFAULTS["min_range"])
    ap.add_argument("--max-range", type=float, default=1.0)
    ap.add_argument("--dilate", type=int, default=9, help="jaw mask dilation [px] (floor.py near_robot: 9)")
    ap.add_argument("--out", default="")
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("measure_view_polygon")
    depths, info = [], {}
    lock = threading.Lock()

    def on_depth(m):
        d = cv2.imdecode(np.frombuffer(m.data[12:], np.uint8), cv2.IMREAD_UNCHANGED)
        if d is not None:
            with lock:
                depths.append(d)

    qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(CompressedImage, a.depth, on_depth, qos)
    node.create_subscription(CameraInfo, a.info, lambda m: info.setdefault("K", list(m.k)), qos)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    t0 = time.time()
    while len(depths) < a.frames or "K" not in info:
        if time.time() - t0 > 30:
            sys.exit(f"{len(depths)} depth frames, camera_info {'K' in info} in 30 s")
        time.sleep(0.05)
    with lock:
        D = np.stack(depths[-a.frames:]).astype(np.float32)
    D[D == 0] = np.nan
    depth = np.nan_to_num(np.nanmedian(D, axis=0), nan=0.0).astype(np.uint16)
    K = info["K"]
    h, w = depth.shape

    jaw = cv2.imread(a.mask, cv2.IMREAD_GRAYSCALE)
    jaw = cv2.resize(jaw, (w, h), interpolation=cv2.INTER_NEAREST) > 0 if jaw is not None else np.zeros((h, w), bool)
    if a.dilate > 0:
        jaw = cv2.dilate(jaw.astype(np.uint8), np.ones((a.dilate, a.dilate), np.uint8)) > 0

    P = points_from_depth(depth, K)
    valid = (depth > 0) & ~jaw & (P[..., 2] >= a.min_range) & (P[..., 2] <= a.max_range)
    n, d, ratio = fit_plane(P[::4, ::4][(depth > 0)[::4, ::4]])
    n = np.asarray(n, float)
    s = np.linalg.norm(n)
    n, d = n / s, d / s
    if d < 0:
        n, d = -n, -d
    fwd = np.array([0.0, 0.0, 1.0]) - n[2] * n
    fwd /= np.linalg.norm(fwd)
    left = np.cross(n, fwd)
    foot = -d * n
    tilt = np.degrees(np.arccos(abs(n[2])))
    print(f"camera {d:.3f} m above the floor, optical axis {90 - tilt:.1f} deg below horizontal, plane inliers "
          f"{ratio:.0%}, {a.frames} frames")

    # every pixel's ray onto the floor plane (objects counted at their floor spot)
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    rays = np.stack([u, v, np.ones_like(u)], -1).astype(float) @ np.linalg.inv(np.array(K).reshape(3, 3)).T
    t = -d / (rays @ n)
    G = rays * t[..., None] - foot
    fw, lf = G @ fwd, G @ left
    res, X0, X1, Y0, Y1 = 0.01, 0.0, 1.0, -0.8, 0.8
    gx = ((fw - X0) / res).astype(int)
    gy = ((lf - Y0) / res).astype(int)
    nx, ny = int((X1 - X0) / res), int((Y1 - Y0) / res)
    ok = (t > 0) & (gx >= 0) & (gx < nx) & (gy >= 0) & (gy < ny)
    tot = np.zeros((nx, ny))
    vis = np.zeros((nx, ny))
    np.add.at(tot, (gx[ok], gy[ok]), 1)
    np.add.at(vis, (gx[ok], gy[ok]), valid[ok])
    seen = ((tot > 0) & (vis / np.maximum(tot, 1) > 0.5)).astype(np.uint8)
    seen = cv2.morphologyEx(seen, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    seen = cv2.morphologyEx(seen, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cs, _ = cv2.findContours(seen, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cs:
        sys.exit("no seen floor")
    c = max(cs, key=cv2.contourArea)
    poly = cv2.approxPolyDP(c, 1.5, True)[:, 0]   # (gy, gx) grid cells
    pts = [(X0 + (p[1] + 0.5) * res, Y0 + (p[0] + 0.5) * res) for p in poly]
    flat = ", ".join(f"{x:.3f}, {y:.3f}" for x, y in pts)
    area = cv2.contourArea(c) * res * res
    print(f"view_polygon: [{flat}]")
    print(f"area {area:.3f} m^2, {len(pts)} corners, forward {min(p[0] for p in pts):.2f}..{max(p[0] for p in pts):.2f} m, "
          f"left {min(p[1] for p in pts):.2f}..{max(p[1] for p in pts):.2f} m")
    if a.out:
        img = cv2.cvtColor(seen * 255, cv2.COLOR_GRAY2BGR)
        cv2.polylines(img, [poly.reshape(-1, 1, 2)], True, (0, 0, 255), 1)
        cv2.imwrite(a.out, cv2.resize(img[::-1, ::-1], None, fx=4, fy=4, interpolation=cv2.INTER_NEAREST))
    rclpy.shutdown()


if __name__ == "__main__":
    main()
