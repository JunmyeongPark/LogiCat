"""Lateral part of our Pure Pursuit (no ROS).

Split out of yawcomp_localization_kit/tools/pp_controller.py (real-robot validated: L_d 0.12 m, big_s out-and-back
RMSE 0.70 cm); the math is unchanged, test_lateral_longitudinal.py checks it gives the same (v, w).
Every control step:
  1. closest path point to the robot, searched forward only (loops / S-curves are safe)
  2. lookahead L_d: fixed `ld`, or 'curv': between ld_max and ld_min from the curvature ahead
  3. carrot = first path point at least L_d from the robot (the path end if none)
  4. alpha = angle from the robot heading to the carrot; curvature 2 sin(alpha) / d  ->  w = v * curvature
The start turn in place (carrot more than rotate_angle off) is here too, the core runs it in its TURN state.
REVERSE: the caller passes the heading turned by 180 deg and negates v.
"""
import math
from dataclasses import dataclass

import numpy as np

STEP = 0.01   # m between path points: paths are resampled to this spacing


@dataclass
class LateralParams:
    mode: str = 'fixed'            # 'fixed' or 'curv'
    ld: float = 0.12               # fixed lookahead [m] (chosen 2026-12-04: big_s out-and-back sweep)
    ld_min: float = 0.10           # curv: lookahead in tight curves / turn changes [m]
    ld_max: float = 0.15           # curv: lookahead on straights and gentle curves [m]
    k_lo: float = 1.5              # curv: |kappa| [1/m] at or below which ld_max is used
    k_hi: float = 3.5              # curv: |kappa| [1/m] at or above which ld_min is used
    preview: float = 0.30          # curv: how far ahead the curvature is looked at [m]
    w_max: float = 1.5             # rad/s (real body yaw rate limit measured ~1.5)
    rotate_angle: float = math.radians(45)   # start turn in place if the carrot is further off than this
    rotate_w: float = 0.8          # rad/s for that turn
    rotate_done: float = math.radians(8)     # once turning, keep turning until the carrot is within this


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def resample(xy, step=STEP):
    """(N, 2) points -> points every `step` m along the polyline (repeated points dropped, end kept)."""
    xy = np.asarray(xy, dtype=float)
    seg = np.hypot(*np.diff(xy, axis=0).T)
    keep = np.concatenate([[True], seg > 1e-6])
    xy, seg = xy[keep], seg[keep[1:]]
    if len(xy) < 2:
        return np.vstack([xy[-1:], xy[-1:]])        # zero-length path: only the end point
    s = np.concatenate([[0], np.cumsum(seg)])
    n = max(2, int(s[-1] / step) + 1)
    si = np.linspace(0, s[-1], n)
    return np.column_stack([np.interp(si, s, xy[:, 0]), np.interp(si, s, xy[:, 1])])


def path_curvature(xy):
    d = np.gradient(xy, axis=0)
    h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    k = np.gradient(h) / STEP
    return np.convolve(k, np.ones(9) / 9, mode='same')    # 9 cm smoothing: ignore point-to-point noise


class LateralController:
    def __init__(self, xy, params=None, start_idx=0):
        """xy: path resampled to STEP (see resample()); start_idx: carry on from this point."""
        self.xy = np.asarray(xy, dtype=float)
        self.p = params or LateralParams()
        self.ksigned = path_curvature(self.xy)
        d = np.gradient(self.xy, axis=0)
        self.hd = np.arctan2(d[:, 1], d[:, 0])      # path heading per point
        self.n = len(self.xy) - 1
        self.idx = int(start_idx)
        self.turning = False                        # start turn in place running (hysteresis)
        # last step
        self.ld = self.ka = math.nan
        self.carrot = self.n
        self.alpha = 0.0
        self.dc = 1e-3

    @staticmethod
    def nearest_index(xy, x, y):
        """Closest point over the whole path (used once, to carry on when a path arrives mid-drive)."""
        return int(np.argmin(np.hypot(xy[:, 0] - x, xy[:, 1] - y)))

    @property
    def length(self):
        return self.n * STEP

    def remaining(self):
        """Path length left from the closest point [m]."""
        return (self.n - self.idx) * STEP

    def dist_end(self, x, y):
        return math.hypot(self.xy[self.n, 0] - x, self.xy[self.n, 1] - y)

    def lookahead(self, i):
        p = self.p
        if p.mode == 'fixed':
            return p.ld, 0.0
        j = min(len(self.xy), i + max(1, int(p.preview / STEP)))
        seg = self.ksigned[i:j]
        # tight curve -> large |kappa|; change of turn direction (S-bend) -> large spread of signed kappa
        ka = float(max(np.max(np.abs(seg)), np.max(seg) - np.min(seg)))
        if ka <= p.k_lo:
            return p.ld_max, ka
        if ka >= p.k_hi:
            return p.ld_min, ka
        f = (ka - p.k_lo) / (p.k_hi - p.k_lo)
        return p.ld_max + f * (p.ld_min - p.ld_max), ka

    def update(self, x, y, yaw):
        """Advance the closest point (forward only) and compute carrot and alpha for the pose."""
        xy = self.xy
        lo, hi = max(0, self.idx - 20), min(len(xy), self.idx + 150)
        d = np.hypot(xy[lo:hi, 0] - x, xy[lo:hi, 1] - y)
        self.idx = max(self.idx, lo + int(np.argmin(d)))
        i = self.idx
        self.ld, self.ka = self.lookahead(i)
        dd = np.hypot(xy[i:, 0] - x, xy[i:, 1] - y)
        far = np.nonzero(dd >= self.ld)[0]
        self.carrot = j = i + int(far[0]) if far.size else self.n
        cx, cy = xy[j]
        self.dc = max(math.hypot(cx - x, cy - y), 1e-3)
        self.alpha = wrap(math.atan2(cy - y, cx - x) - yaw)

    def omega(self, v):
        """Turn rate for forward speed v on the arc through the carrot (clipped to w_max)."""
        p = self.p
        return float(np.clip(v * 2.0 * math.sin(self.alpha) / self.dc, -p.w_max, p.w_max))

    def start_turn(self):
        """Turn rate of the start turn in place, or None when the carrot is close enough ahead to drive."""
        p, alpha = self.p, self.alpha
        if abs(alpha) > p.rotate_angle or (self.turning and abs(alpha) > p.rotate_done):
            self.turning = True
            w = math.copysign(p.rotate_w, alpha)
            if abs(alpha) < math.radians(25):       # slow down near the end of the turn (dead time 63 ms)
                w *= max(0.3, abs(alpha) / math.radians(25))
            return w
        self.turning = False
        return None

    def error(self, x, y):
        """Lateral error (m, + = robot left of the path) and distance along the path [m] at the closest point."""
        i = self.idx
        h = self.hd[i]
        dx, dy = x - self.xy[i, 0], y - self.xy[i, 1]
        return -math.sin(h) * dx + math.cos(h) * dy, i * STEP + math.cos(h) * dx + math.sin(h) * dy
