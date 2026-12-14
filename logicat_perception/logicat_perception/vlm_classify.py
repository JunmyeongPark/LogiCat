"""Object class from the model server's VLM (learning/smolvla/model_server.py, /model/classify) times the shape
likelihood, as learning/smolvla/floor_classify.py does in one process.

Crops: each object's bbox with a margin, padded to a square with gray; the other objects (their image hull) are grayed
first, so a neighbour touching it or standing in front of it does not end up in its crop (a lying carton beside a red
can read "can 0.89" from a crop that still showed the can, 2026-12-10). The server resizes to the policy's input size.
"""
import cv2
import numpy as np

from .shape_fit import class_likelihood

CLASSES = ["can", "bottle", "carton"]
# fitted size per class (mm): long side min..max, short side max, middle side max (learning/smolvla/robot_run.py
# CLASS_SIZE, from the 2026-12-10 detections: can 105-133 x 44-59 x 21-50, bottle 138-178 x 44-60, carton 74-128 x
# 36-56 x 24-53). Rejects jaw-edge scraps (a "carton" 47-50 mm long) and the arena's 205 x 205 x 70 mm wall boxes.
# can min 95 -> 85 (2026-12-13 16:20: a whole lying can, VLM can 0.87, fitted 93 mm -> unknown -> remembered as no object)
CLASS_SIZE = {"can": (85, 150, 70, 75), "bottle": (120, 260, 68, 68), "carton": (70, 160, 65, 80)}


# A confident VLM (conf >= trust) keeps its class unless the long side is clearly off: a lying carton seen end-on
# fitted 52-69 mm with carton 0.69-0.74, became unknown, was remembered as "no object" and driven over
# (user 2026-12-13 16:4x). Scraps below TRUSTED_MIN and wall boxes (over the class max + TRUSTED_OVER) stay out.
TRUSTED_MIN, TRUSTED_OVER = 50, 20


def size_reject(cls, fit, conf=0.0, trust=1.1):
    """Why the fitted solid cannot be a `cls` (None = plausible). fit: a shape_fit dict."""
    if not fit or cls not in CLASS_SIZE:
        return None
    if fit.get("shape") == "cylinder":
        d = sorted([2000 * fit["r"]] * 2 + [1000 * fit["length"]])
    elif fit.get("shape") == "box":
        d = sorted(1000 * float(v) for v in fit["dims"])
    else:
        return None
    lo, hi, short_max, mid_max = CLASS_SIZE[cls]
    if conf >= trust:
        lo, hi = min(lo, TRUSTED_MIN), hi + TRUSTED_OVER
    if not lo <= d[2] <= hi:
        return f"long side {d[2]:.0f} mm outside {lo}-{hi}"
    if d[0] > short_max:
        return f"short side {d[0]:.0f} mm over {short_max}"
    if d[1] > mid_max:
        return f"middle side {d[1]:.0f} mm over {mid_max}"
    return None
GRAY = (128, 128, 128)


def hide_others(color_bgr, objs, i):
    out = color_bgr.copy()
    for j, o in enumerate(objs):
        if j != i and o.get("hull") is not None:
            cv2.fillConvexPoly(out, o["hull"], GRAY)
    return out


def square_crop(color_bgr, bbox, margin=0.15):
    """bbox (x1, y1, x2, y2) with `margin` of its size on each side, padded to a square with gray (BGR uint8)."""
    h, w = color_bgr.shape[:2]
    x1, y1, x2, y2 = bbox
    mx, my = int((x2 - x1) * margin), int((y2 - y1) * margin)
    x1, y1, x2, y2 = max(0, x1 - mx), max(0, y1 - my), min(w, x2 + mx), min(h, y2 + my)
    c = color_bgr[y1:y2, x1:x2]
    s = max(c.shape[:2])
    sq = np.full((s, s, 3), 128, np.uint8)
    oy, ox = (s - c.shape[0]) // 2, (s - c.shape[1]) // 2
    sq[oy:oy + c.shape[0], ox:ox + c.shape[1]] = c
    return sq


def crops_for(color_bgr, objs, margin=0.15):
    return [square_crop(hide_others(color_bgr, objs, i), o["bbox"], margin) for i, o in enumerate(objs)]


def combine(vlm, objs, classes=CLASSES):
    """VLM probabilities (B x C) x shape likelihood of each fitted solid -> normalised B x C."""
    shape_l = np.array([[class_likelihood(o.get("fit"), classes)[c] for c in classes] for o in objs])
    p = np.asarray(vlm, float) * shape_l
    return p / np.maximum(p.sum(1, keepdims=True), 1e-9)
