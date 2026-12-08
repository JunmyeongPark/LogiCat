"""Shape/size rules: a fitted solid (shape_fit.fit_objects) -> object class, posture, confidence, floor yaw.

No learned classifier yet. A VLM (or any image classifier) would multiply its class probabilities with
shape_fit.class_likelihood() here; until then the shape and size decide alone.

  box                                   -> carton (standing if its height is its longest side)
  cylinder, length 118-145 mm           -> can     (measured cans 127-137 mm)
  cylinder, length > 145 mm             -> bottle
  cylinder standing, shorter than a can -> bottle, low confidence (short bottle body)
  cylinder lying, shorter than a can    -> unknown (partial view: a can or a bottle cut by the image/jaw)
  no shape fitted                       -> unknown
"""
import math

import numpy as np

CAN, BOTTLE, CARTON, UNKNOWN = "can", "bottle", "carton", "unknown"
POSTURE_UNKNOWN, POSTURE_STANDING, POSTURE_LYING = 0, 1, 2  # FloorObject.POSTURE_*
CAN_LENGTH = (0.118, 0.145)


def classify(f):
    """f: one dict from shape_fit.fit_objects (or None). Returns (object_class, posture, confidence)."""
    shape = f.get("shape") if f else None
    score = float(np.clip(f.get("score", 0.0), 0.0, 1.0)) if f else 0.0
    if shape == "box":
        w, l, top = f["dims"]
        posture = POSTURE_STANDING if top >= max(w, l) else POSTURE_LYING
        return CARTON, posture, 0.9 * score
    if shape == "cylinder":
        posture = POSTURE_STANDING if f.get("pose") == "standing" else POSTURE_LYING
        length = float(f["length"])
        if CAN_LENGTH[0] <= length <= CAN_LENGTH[1]:
            return CAN, posture, 0.8 * score
        if length > CAN_LENGTH[1]:
            return BOTTLE, posture, 0.8 * score
        if posture == POSTURE_STANDING:
            return BOTTLE, posture, 0.4 * score
        return UNKNOWN, posture, 0.3 * score
    return UNKNOWN, POSTURE_UNKNOWN, 0.0


def _unit(v):
    v = np.asarray(v, float)
    n = np.linalg.norm(v)
    return v / n if n > 1e-9 else None


def floor_axes(n):
    """(forward, left) unit vectors on the floor, camera optical frame; same as logicat_mission floor_to_map():
    forward = optical axis + image up, projected on the floor; left = n x forward (counterclockwise from above)."""
    n = _unit(n)
    proj = lambda v: np.asarray(v, float) - n * (n @ np.asarray(v, float))  # noqa: E731
    fwd = _unit(proj([0.0, 0.0, 1.0]) + proj([0.0, -1.0, 0.0]))
    if fwd is None:
        return None, None
    return fwd, np.cross(n, fwd)


def floor_yaw(axis_cam, n, undirected=True):
    """Angle of a camera-frame direction on the floor, counterclockwise from the camera's forward direction [rad].
    An undirected axis (long axis of an object) is folded into (-pi/2, pi/2]. 0 if it has no floor component."""
    if axis_cam is None:
        return 0.0
    fwd, left = floor_axes(n)
    if fwd is None:
        return 0.0
    a = np.asarray(axis_cam, float)
    a = a - _unit(n) * (_unit(n) @ a)
    if np.linalg.norm(a) < 1e-6:
        return 0.0
    yaw = math.atan2(a @ left, a @ fwd)
    if undirected:
        if yaw > math.pi / 2:
            yaw -= math.pi
        elif yaw <= -math.pi / 2:
            yaw += math.pi
    return yaw
