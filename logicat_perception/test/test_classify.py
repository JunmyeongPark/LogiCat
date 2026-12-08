"""Shape/size classification rules and the floor-yaw convention (no ROS, no camera)."""
import math

import numpy as np

from logicat_perception import classify as C


def cyl(pose, length, score=1.0):
    return dict(shape="cylinder", pose=pose, r=0.027, length=length, score=score)


def test_classes_from_shape_and_size():
    assert C.classify(cyl("standing", 0.132))[:2] == (C.CAN, C.POSTURE_STANDING)
    assert C.classify(cyl("lying", 0.130))[:2] == (C.CAN, C.POSTURE_LYING)
    assert C.classify(cyl("standing", 0.165))[:2] == (C.BOTTLE, C.POSTURE_STANDING)
    assert C.classify(cyl("lying", 0.160))[:2] == (C.BOTTLE, C.POSTURE_LYING)
    assert C.classify(cyl("lying", 0.08))[0] == C.UNKNOWN  # partial lying view
    # carton 39 x 59 x 119 mm: lying flat (top 39) and standing (top 119)
    assert C.classify(dict(shape="box", dims=(0.059, 0.119, 0.039), score=1.0))[:2] == (C.CARTON, C.POSTURE_LYING)
    assert C.classify(dict(shape="box", dims=(0.039, 0.059, 0.119), score=1.0))[:2] == (C.CARTON, C.POSTURE_STANDING)
    assert C.classify(dict(shape="unknown"))[:2] == (C.UNKNOWN, C.POSTURE_UNKNOWN)
    assert C.classify(None)[0] == C.UNKNOWN
    # confidence follows the fit score
    assert C.classify(cyl("standing", 0.132, 0.5))[2] < C.classify(cyl("standing", 0.132, 1.0))[2]


def test_floor_yaw_counterclockwise_from_forward():
    # camera looking 45 deg down: floor normal (toward the camera) in optical frame
    t = math.radians(45)
    n = np.array([0.0, -math.cos(t), -math.sin(t)])
    fwd, left = C.floor_axes(n)
    assert abs(C.floor_yaw(fwd, n)) < 1e-9
    # optical +x is image right, so the floor's left is -x: +90 deg folds to +pi/2
    assert abs(C.floor_yaw(np.array([-1.0, 0, 0]), n, undirected=False) - math.pi / 2) < 1e-9
    assert abs(C.floor_yaw(np.array([1.0, 0, 0]), n, undirected=False) + math.pi / 2) < 1e-9
    # an undirected axis pointing backward is the same as forward
    assert abs(C.floor_yaw(-fwd, n)) < 1e-9
    # vertical axis (standing object) has no yaw
    assert C.floor_yaw(n, n) == 0.0
