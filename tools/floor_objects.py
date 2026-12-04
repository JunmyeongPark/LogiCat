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
from shape_fit import Floor, describe, fit_objects, outline_points  # noqa: E402
from wrist_deproject import Receiver  # noqa: E402


def points_from_depth(depth_mm, K):
    h, w = depth_mm.shape
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    z = depth_mm.astype(np.float32) / 1000.0
    u, v = np.meshgrid(np.arange(w, dtype=np.float32), np.arange(h, dtype=np.float32))
    return np.dstack([(u - cx) * z / fx, (v - cy) * z / fy, z])  # h x w x 3


def fit_plane(pts, iters=200, tol=0.01, n_score=3000, rng=np.random.default_rng(0)):
    """RANSAC plane n.p + d = 0 with n pointing toward the camera (d > 0). Returns (n, d, inlier ratio).

    All hypotheses are scored at once on a random subset of `n_score` points, then refined on all inliers."""
    sub = pts[rng.choice(len(pts), min(n_score, len(pts)), replace=False)]
    s = pts[rng.choice(len(pts), (iters, 3))]  # iters x 3 x 3
    n = np.cross(s[:, 1] - s[:, 0], s[:, 2] - s[:, 0])
    norm = np.linalg.norm(n, axis=1)
    ok = norm > 1e-9
    n, s = n[ok] / norm[ok, None], s[ok]
    d = -np.einsum("ij,ij->i", n, s[:, 0])
    score = (np.abs(sub @ n.T + d) < tol).sum(0)
    b = int(score.argmax())
    inl = pts[np.abs(pts @ n[b] + d[b]) < tol]  # refine with least squares on inliers
    c = inl.mean(0)
    nb = np.linalg.svd(inl - c, full_matrices=False)[2][2]
    db = -nb @ c
    if db < 0:  # camera (origin) on the positive side
        nb, db = -nb, -db
    return nb, db, len(inl) / len(pts)


def find_objects(color, depth_mm, K, a, robot_mask=None):
    """robot_mask: pixels removed as robot (gripper jaw); objects touching it are flagged like the image border."""
    h, w = depth_mm.shape
    P = points_from_depth(depth_mm, K)
    valid = (depth_mm > 0) & (P[..., 2] < a.max_range)
    valid[int(h * (1 - a.ignore_bottom)):] = False
    sample = P[::a.step, ::a.step][valid[::a.step, ::a.step]]
    n, d, ratio = fit_plane(sample)
    height = P @ n + d  # metres above the floor (camera side positive)
    mask = (valid & (height > a.min_height)).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    # cut the mask at depth jumps so objects that overlap in the image but not in 3D stay apart
    Z = P[..., 2]
    jump = np.zeros_like(mask, bool)
    jump[:, :-1] |= np.abs(np.diff(Z, axis=1)) > a.edge_dz
    jump[:-1, :] |= np.abs(np.diff(Z, axis=0)) > a.edge_dz
    mask[jump] = 0
    k, lab = cv2.connectedComponents(mask)
    Pf, Hf = P.reshape(-1, 3), height.ravel()
    idx = np.flatnonzero(lab)
    labels = lab.ravel()[idx]
    order = np.argsort(labels, kind="stable")
    idx, labels = idx[order], labels[order]
    starts = np.searchsorted(labels, np.arange(1, k + 1))
    pieces = [idx[starts[i - 1]:starts[i]] for i in range(1, k)]
    pieces = [q for q in pieces if len(q) >= a.min_piece]
    # merge pieces whose closest 3D points are within group_m (straw + cup, transparent parts split by holes)
    rng = np.random.default_rng(0)
    pts = [Pf[q if len(q) <= 300 else rng.choice(q, 300, replace=False)] for q in pieces]
    parent = list(range(len(pieces)))

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i
    for i in range(len(pieces)):
        for j in range(i + 1, len(pieces)):
            if root(i) != root(j) and np.min(np.linalg.norm(pts[i][:, None] - pts[j][None], axis=2)) < a.group_m:
                parent[root(j)] = root(i)
    groups = {}
    for i, q in enumerate(pieces):
        groups.setdefault(root(i), []).append(q)
    near_robot = cv2.dilate(robot_mask.astype(np.uint8), np.ones((9, 9), np.uint8)).ravel() > 0 if robot_mask is not None else None
    floor = Floor(n, d)
    rng = np.random.default_rng(0)
    objs = []
    for qs in groups.values():
        sel = np.concatenate(qs)
        if len(sel) < a.min_pixels:
            continue
        if np.median(Pf[sel, 2]) < a.min_range:  # nearer than the floor can be: jaw-edge depth artifacts
            continue
        sub = sel if len(sel) <= 1500 else rng.choice(sel, 1500, replace=False)
        fits = fit_objects(Pf[sub], floor, rng=rng) if a.fit else [dict(shape="unknown", point_idx=np.arange(len(sub)))]
        for f in fits:
            pix = sel if len(fits) == 1 else sub[f["point_idx"]]
            if len(fits) > 1 and len(pix) < 0.05 * len(sub):
                continue
            ys, xs = np.divmod(pix, w)
            x1, y1, x2, y2 = int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1
            ol = outline_points(f, floor) if f["shape"] != "unknown" else None
            hull_pts = np.c_[xs, ys]
            if ol is not None:  # the fitted solid, projected: covers parts without depth (bottom of a carton etc.)
                pu = K[0] * ol[:, 0] / ol[:, 2] + K[2]
                pv = K[4] * ol[:, 1] / ol[:, 2] + K[5]
                hull_pts = np.r_[hull_pts, np.c_[pu, pv]]
                x1, y1 = max(0, min(x1, int(pu.min()))), max(0, min(y1, int(pv.min())))
                x2, y2 = min(w, max(x2, int(pu.max()) + 1)), min(h, max(y2, int(pv.max()) + 1))
            touches = x1 == 0 or y1 == 0 or x2 == w or (near_robot is not None and bool(near_robot[pix].any()))
            if touches and len(pix) < a.edge_min_pixels * (len(pix) / len(sel)) and len(fits) == 1 and len(sel) < a.edge_min_pixels:
                continue  # small scrap cut off at the image border
            center = f["center"] if "center" in f and f["shape"] != "unknown" else np.median(Pf[pix], axis=0)
            objs.append(dict(bbox=(x1, y1, x2, y2), pixels=len(pix) if len(fits) == 1 else int(len(pix) * len(sel) / len(sub)),
                             xyz=np.round(center, 3).tolist(), height=float(np.percentile(Hf[pix], 95).round(3)),
                             frame_id="camera_color_optical_frame", long_axis_camera=f.get("long_axis_camera"),
                             touches_edge=touches, shape=describe(f) if f["shape"] != "unknown" else "unknown shape",
                             fit=f, hull=cv2.convexHull(hull_pts.astype(np.int32))))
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
        cv2.putText(img, "%.2f %.2f %.2f %s" % (*o["xyz"], o.get("shape", "")), (x1, max(15, y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--min-height", type=float, default=0.015, help="m above the floor to count as object")
    ap.add_argument("--max-range", type=float, default=1.5, help="m; farther depth is ignored")
    ap.add_argument("--ignore-bottom", type=float, default=0.0, help="fraction of image rows at the bottom to drop")
    ap.add_argument("--edge-dz", type=float, default=0.02, help="m; depth jump between neighbours that splits objects")
    ap.add_argument("--group-m", type=float, default=0.03, help="m; pieces whose closest points are nearer merge")
    ap.add_argument("--min-piece", type=int, default=30, help="px; smaller pieces are dropped before merging")
    ap.add_argument("--min-pixels", type=int, default=300)
    ap.add_argument("--min-range", type=float, default=0.35, help="m; clusters nearer than this are robot/jaw artifacts")
    ap.add_argument("--no-fit", dest="fit", action="store_false", help="skip cylinder/box fitting")
    ap.add_argument("--edge-min-pixels", type=int, default=1500, help="objects touching the image border need this many pixels")
    ap.add_argument("--step", type=int, default=4)
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--save", type=Path)
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("floor_objects")
    rx = Receiver(node)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    while rx.latest()[2] is None or len(rx.depths) < rx.depths.maxlen:
        time.sleep(0.05)
    while True:
        color, depth, K = rx.latest_stable()
        t = time.perf_counter()
        objs, (n, d, ratio), mask = find_objects(color, depth, K, a, rx.mask)
        dt = time.perf_counter() - t
        img = draw(color, objs, mask, a)
        if a.once:
            print(f"floor: n={n.round(3).tolist()} d={d:.3f} m (camera height above plane), inliers {ratio:.0%}, {dt*1000:.0f} ms")
            for o in objs:
                print(" ", {k: v for k, v in o.items() if k not in ("fit", "hull")})
            if a.save:
                cv2.imwrite(str(a.save), img)
            sys.stdout.flush()
            os._exit(0)
        cv2.imshow("floor objects", img)
        if cv2.waitKey(30) in (27, ord("q")):
            os._exit(0)


if __name__ == "__main__":
    main()
