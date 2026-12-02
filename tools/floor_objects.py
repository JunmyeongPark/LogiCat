"""Find objects on the floor from the wrist D435 depth: fit the floor plane, treat what sticks out of it as objects.

Runs on the PC (ROS compressed topics, see wrist_deproject.py). For each synced color + aligned depth pair:
  1. depth -> 3D points (camera optical frame), every `--step`-th pixel
  2. RANSAC plane = floor
  3. pixels more than `--min-height` above the plane (toward the camera) and inside `--max-range` are object candidates
  4. connected components -> bbox, pixel count, centroid XYZ (median of the component's points), height above floor

Pixels in `--ignore-bottom` (fraction of image height) are dropped: the robot body/gripper shows there in the observation pose.

    source ~/waffle_mpx/src/tools/lyrical_env.bash && ROS_DOMAIN_ID=42 python3 tools/floor_objects.py --once --save out.jpg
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

sys.path.insert(0, str(Path(__file__).resolve().parent))
from wrist_deproject import Receiver  # noqa: E402


def points_from_depth(depth_mm, K):
    h, w = depth_mm.shape
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    z = depth_mm.astype(np.float32) / 1000.0
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    return np.dstack([(u - cx) * z / fx, (v - cy) * z / fy, z])  # h x w x 3


def fit_plane(pts, iters=200, tol=0.01, rng=np.random.default_rng(0)):
    """RANSAC plane n.p + d = 0 with n pointing toward the camera (d > 0). Returns (n, d, inlier ratio)."""
    best = (None, None, 0)
    for _ in range(iters):
        s = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        d = -n @ s[0]
        k = np.count_nonzero(np.abs(pts @ n + d) < tol)
        if k > best[2]:
            best = (n, d, k)
    n, d, k = best
    inl = pts[np.abs(pts @ n + d) < tol]  # refine with least squares on inliers
    c = inl.mean(0)
    n = np.linalg.svd(inl - c)[2][2]
    d = -n @ c
    if d < 0:  # camera (origin) on the positive side
        n, d = -n, -d
    return n, d, k / len(pts)


def find_objects(color, depth_mm, K, a):
    h, w = depth_mm.shape
    P = points_from_depth(depth_mm, K)
    valid = (depth_mm > 0) & (P[..., 2] < a.max_range)
    valid[int(h * (1 - a.ignore_bottom)):] = False
    sample = P[::a.step, ::a.step][valid[::a.step, ::a.step]]
    n, d, ratio = fit_plane(sample)
    height = P @ n + d  # metres above the floor (camera side positive)
    mask = (valid & (height > a.min_height)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    # group nearby pieces (straw, transparent parts) by dilating before labeling, then keep only real mask pixels
    k, lab, stats, _ = cv2.connectedComponentsWithStats(cv2.dilate(mask, np.ones((a.group, a.group), np.uint8)))
    lab[mask == 0] = 0
    objs = []
    for i in range(1, k):
        sel = lab == i
        area = int(np.count_nonzero(sel))
        if area < a.min_pixels:
            continue
        ys, xs = np.nonzero(sel)
        x, y, bw, bh = xs.min(), ys.min(), xs.max() - xs.min() + 1, ys.max() - ys.min() + 1
        xyz = np.median(P[sel], axis=0)
        objs.append(dict(bbox=(int(x), int(y), int(x + bw), int(y + bh)), pixels=int(area),
                         xyz=xyz.round(3).tolist(), height=float(np.percentile(height[sel], 95).round(3))))
    objs.sort(key=lambda o: -o["pixels"])
    return objs, (n, d, ratio), mask


def draw(color, objs, mask, a):
    img = color.copy()
    h = img.shape[0]
    img[mask > 0] = (0.5 * img[mask > 0] + [0, 0, 127]).astype(np.uint8)
    cv2.line(img, (0, int(h * (1 - a.ignore_bottom))), (img.shape[1], int(h * (1 - a.ignore_bottom))), (255, 0, 0), 1)
    for o in objs:
        x1, y1, x2, y2 = o["bbox"]
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.putText(img, "%.2f %.2f %.2f h%.2f" % (*o["xyz"], o["height"]), (x1, max(15, y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--min-height", type=float, default=0.015, help="m above the floor to count as object")
    ap.add_argument("--max-range", type=float, default=1.5, help="m; farther depth is ignored")
    ap.add_argument("--ignore-bottom", type=float, default=0.2, help="fraction of image rows at the bottom to drop")
    ap.add_argument("--group", type=int, default=25, help="px; pieces closer than this become one object")
    ap.add_argument("--min-pixels", type=int, default=300)
    ap.add_argument("--step", type=int, default=4)
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--save", type=Path)
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("floor_objects")
    rx = Receiver(node)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    while rx.latest()[2] is None or rx.latest()[0] is None:
        time.sleep(0.05)
    while True:
        color, depth, K = rx.latest()
        t = time.perf_counter()
        objs, (n, d, ratio), mask = find_objects(color, depth, K, a)
        dt = time.perf_counter() - t
        img = draw(color, objs, mask, a)
        if a.once:
            print(f"floor: n={n.round(3).tolist()} d={d:.3f} m (camera height above plane), inliers {ratio:.0%}, {dt*1000:.0f} ms")
            for o in objs:
                print(" ", o)
            if a.save:
                cv2.imwrite(str(a.save), img)
            sys.stdout.flush()
            os._exit(0)
        cv2.imshow("floor objects", img)
        if cv2.waitKey(30) in (27, ord("q")):
            os._exit(0)


if __name__ == "__main__":
    main()
