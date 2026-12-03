"""VLA output safety check: cuMotion sphere model + floor box (isaac_ros/cumotion_check).

    isaac_ros/cumotion_check/build.sh && python3 -m pytest tests/test_cumotion_check.py -q
"""
import ast
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "isaac_ros" / "cumotion_check"))
from cumotion_check import FLOOR, MODEL  # noqa: E402

ready = (ROOT / "isaac_ros/cumotion_check/libcumotion_check.so").is_file() and (MODEL / "arm.xrdf").is_file()


def test_floor_matches_moveit_scene():
    tree = ast.parse((ROOT / "tools/add_floor.py").read_text())
    names = next(n for n in tree.body if isinstance(n, ast.Assign) and isinstance(n.targets[0], ast.Tuple))
    values = dict(zip([t.id for t in names.targets[0].elts], ast.literal_eval(names.value)))
    assert (values["X0"], values["X1"], values["HALF_W"], values["THICK"]) == tuple(FLOOR.values())


@pytest.mark.skipif(not ready, reason="build.sh and isaac_ros/prepare_planner.py first")
def test_known_poses():
    from cumotion_check import CollisionChecker
    r = CollisionChecker().check(np.array([
        (0, -1, 0.7, 0.3),           # official home
        (0, -0.446, -1.072, 1.985),  # observe
        (0, -0.52, 0.46, 0.78),      # sim grasp start
        (0, 1.2, 0.0, 1.2),          # leaning far forward: gripper below the floor
    ]))
    assert not r["self"][:3].any() and not r["floor"][:3].any()
    assert r["floor"][3] and r["floor_dist"][3] < 0
