#!/usr/bin/env python3
"""Save the live wrist scene for tests/test_floor_shapes.py: aligned depth (5-frame median, as detection uses), colour
intrinsics K and the robot (jaw) mask -> tests/data/floor_scenes/<name>.npz, plus <name>.jpg (colour, for reading).

The arm in the detection pose; WRIST_NS / WRIST_JAW_MASK as the run uses (learning/smolvla/integ.sh: the 10 Hz relay,
closed-jaw mask). Prints what the detector finds now.

    source ~/waffle_mpx/src/tools/lyrical_env.bash; ROS_DOMAIN_ID=42 ROS_DISCOVERY_SERVER=127.0.0.1:11811 \\
      WRIST_NS=/camera/wrist_d435_lo ~/.venvs/smolvla/bin/python tools/save_floor_scene.py carpet_can_carton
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

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from floor_objects import find_objects  # noqa: E402
from wrist_deproject import Receiver  # noqa: E402

OUT = HERE.parent / "tests" / "data" / "floor_scenes"
ARGS = argparse.Namespace(min_height=0.015, max_range=1.5, ignore_bottom=0.0, step=4, edge_dz=0.02, group_m=0.03,
                          min_piece=30, min_pixels=300, edge_min_pixels=1500, min_range=0.35, fit=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name")
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("save_floor_scene")
    rx = Receiver(node)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    t = time.monotonic()
    while rx.latest()[2] is None or len(rx.depths) < rx.depths.maxlen:
        if time.monotonic() - t > 20:
            sys.exit("no depth/colour frames (camera on pa01, WRIST_NS)")
        time.sleep(0.05)
    color, depth, K = rx.latest_stable()
    OUT.mkdir(parents=True, exist_ok=True)
    mask = rx.mask if rx.mask is not None else np.zeros(depth.shape, bool)
    np.savez_compressed(OUT / f"{a.name}.npz", depth=depth, K=np.asarray(K, float), mask=mask)
    cv2.imwrite(str(OUT / f"{a.name}.jpg"), color, [cv2.IMWRITE_JPEG_QUALITY, 85])
    objs, _, _ = find_objects(color, depth, list(K), ARGS, mask)
    print(f"saved {OUT / a.name}.npz/.jpg; {len(objs)} object(s), sorted by image x:")
    for o in sorted(objs, key=lambda o: (o["bbox"][0] + o["bbox"][2]) / 2):
        print(f"  x {(o['bbox'][0] + o['bbox'][2]) / 2:5.0f}  {o['shape']}{'  partial' if o['touches_edge'] else ''}")
    sys.stdout.flush()
    os._exit(0)


if __name__ == "__main__":
    main()
