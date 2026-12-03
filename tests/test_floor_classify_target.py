"""A1: which object sets the gripper Goal Current, and when nothing is applied.

    source tools/lyrical_env.bash && ~/vla/lerobot/.venv/bin/python -m pytest tests/test_floor_classify_target.py -q
"""
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "learning" / "smolvla"), str(ROOT / "learning"), str(ROOT / "tools")]
from floor_classify import CLASSES, GOAL_CURRENT, pick_target  # noqa: E402
from smolvla_branch import MATERIALS, material_to_task  # noqa: E402


def obj(z, shape="standing cylinder"):
    return {"xyz": np.array([0.0, 0.0, z]), "shape": shape}


def test_nearest_object_is_target():
    objs = [obj(0.6), obj(0.3)]
    probs = np.array([[0.9, 0.05, 0.05], [0.05, 0.05, 0.9]])
    assert pick_target(objs, probs, CLASSES, 0.8)[:2] == (1, "carton")


def test_low_probability_or_unknown_shape_applies_nothing():
    probs = np.array([[0.6, 0.3, 0.1]])
    assert pick_target([obj(0.3)], probs, CLASSES, 0.8)[1] is None
    assert pick_target([obj(0.3, "unknown shape")], np.array([[0.99, 0.0, 0.01]]), CLASSES, 0.8)[1] is None
    assert pick_target([], [], CLASSES, 0.8)[:2] == (None, None)


def test_names_and_currents_agree():
    assert set(CLASSES) == set(MATERIALS) == set(GOAL_CURRENT)
    assert GOAL_CURRENT == {"can": 90, "bottle": 90, "carton": 60}
    assert material_to_task("can") == "pick up the can"  # Isaac dataset task sentence
