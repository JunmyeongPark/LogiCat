"""Regression test for floor-object detection + cylinder/box fitting on saved wrist D435 frames (2026-12-02, desk).

Each scene: aligned depth (mm), color intrinsics K, robot (jaw) mask. Expected shapes per object, sorted by image x:
  lying : lying Coca-Cola can, lying Choco Emong carton (left edge), lying Pokemon soda PET bottle
  bstand: standing crushed Sol-ui-nun can, standing PET bottle
  pair  : standing Coca-Cola can touching a standing Choco Emong carton
  mix   : lying crushed Sol-ui-nun can (fits a box), flat carton, standing PET bottle; a lying Coca-Cola can mostly
          hidden behind the bottle and the jaw is NOT found (known limitation, not asserted)
  sep4  : standing crushed Sol-ui-nun can (box or standing cylinder, both fine), flat carton behind it, standing PET
          bottle, standing Coca-Cola can; none touching
  carpet_canlie_cartonstand (2026-12-10, grey carpet, closed jaw, camera tilted down): lying crushed Coca-Cola can
          (box or lying cylinder) touching a standing Choco Emong carton
  carpet_canstand_cartonlie (same place): standing Coca-Cola can touching a lying Choco Emong carton
  carpet_canlie_cartonlie (same place): lying white/green carton (left) touching a lying slim Coca-Cola can
  carpet_down74_cartonstand (camera 74 deg down, joint1 -0.30): standing white/green carton just ahead, and the robot's
          own plates in view (boxes ~60 x 23 x 100 mm; robot_run skips them by position)

    /usr/bin/python3 -m pytest tests/test_floor_shapes.py -q     (ROS env sourced: floor_objects imports rclpy)
"""
import argparse
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
fo = pytest.importorskip("floor_objects")

DATA = ROOT / "tests" / "data" / "floor_scenes"
EXPECTED = {
    "lying": [("box", None), ("cylinder", "lying"), ("cylinder", "lying")],
    "bstand": [("cylinder", "standing"), ("cylinder", "standing")],
    "pair": [("box", None), ("cylinder", "standing")],
    "mix": [("box", None), ("box", None), ("cylinder", "standing")],
    "sep4": [{("box", None), ("cylinder", "standing")}, ("box", None), ("cylinder", "standing"), ("cylinder", "standing")],
    "carpet_canlie_cartonstand": [{("box", None), ("cylinder", "lying")}, ("box", None)],
    "carpet_canstand_cartonlie": [("cylinder", "standing"), ("box", None)],
    "carpet_canlie_cartonlie": [("box", None), ("cylinder", "lying")],
    "carpet_down74_cartonstand": [{("box", None), ("cylinder", "standing")}, ("box", None), {("box", None), ("cylinder", "standing")}],
}
ARGS = argparse.Namespace(min_height=0.015, max_range=1.5, ignore_bottom=0.0, step=4, edge_dz=0.02, group_m=0.03,
                          min_piece=30, min_pixels=300, edge_min_pixels=1500, min_range=0.27, fit=True)


@pytest.mark.parametrize("scene", sorted(EXPECTED))
def test_shapes(scene):
    z = np.load(DATA / f"{scene}.npz")
    color = np.zeros(z["depth"].shape + (3,), np.uint8)
    objs, _, _ = fo.find_objects(color, z["depth"], list(z["K"]), ARGS, z["mask"])
    # unknown shapes are never a target (robot_run detected_pose -> None): leave them out
    got = sorted(((o["bbox"][0] + o["bbox"][2]) / 2, o["fit"]["shape"], o["fit"].get("pose")) for o in objs
                 if o["fit"]["shape"] != "unknown")
    got = [(s, p if s == "cylinder" else None) for _, s, p in got]
    want = EXPECTED[scene]
    ok = len(got) == len(want) and all(g in w if isinstance(w, set) else g == w for g, w in zip(got, want))
    assert ok, f"{scene}: {got}"
