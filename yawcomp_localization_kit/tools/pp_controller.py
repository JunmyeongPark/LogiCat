#!/usr/bin/env python3
"""Our own Pure Pursuit (lateral) with a fixed or curvature-adaptive lookahead, plus a simple speed profile.

Pure Pursuit, every control step:
  1. closest path point to the robot (searched forward only, so loops/S-curves are safe)
  2. lookahead distance L_d
       fixed:     L_d = ld
       curvature: look at the path curvature in a preview window ahead of the robot and pick
                  L_d between ld_max (straight / gentle) and ld_min (tight curve or a change of turn):
                    kappa_ahead <= k_lo  ->  ld_max
                    kappa_ahead >= k_hi  ->  ld_min
                    in between           ->  linear
                  kappa_ahead = max( max |kappa|, max kappa - min kappa ) over [s, s + preview]:
                  the second term is large where the turn changes direction (S-bend), which is where
                  Pure Pursuit cuts the corner most, even if both curves on their own are gentle
  3. carrot = first path point at least L_d away from the robot (the path end if none)
  4. alpha = angle from the robot heading to the carrot
     curvature command  k = 2 sin(alpha) / d   (d = actual distance to the carrot)
     w = v * k   (clipped to w_max)
  5. speed: constant v; within `approach` of the path end it drops linearly to v_min (like RPP);
     if |alpha| > rotate_angle at the start the robot first turns in place.
The class is pure Python (no ROS): the caller feeds it the robot pose and sends (v, w) to the robot
"""
import math
from dataclasses import dataclass

import numpy as np

STEP = 0.01   # m between path points: resample the path to this spacing before PurePursuit(xy)


@dataclass
class PPParams:
    v: float = 0.20                # m/s target speed (2026-12-04 choice; wheel_max lowers it in tight turns)
    mode: str = 'fixed'            # 'fixed' or 'curv'
    ld: float = 0.12               # fixed lookahead, m (chosen 2026-12-04: big_s out-and-back sweep)
    ld_min: float = 0.10           # curv: lookahead in tight curves / turn changes, m
    ld_max: float = 0.15           # curv: lookahead on straights and gentle curves, m
    k_lo: float = 1.5              # curv: |kappa| (1/m) at or below which ld_max is used   (R >= 0.67 m)
    k_hi: float = 3.5              # curv: |kappa| (1/m) at or above which ld_min is used   (R <= 0.29 m)
    preview: float = 0.30          # curv: how far ahead the curvature is looked at, m
    w_max: float = 1.5             # rad/s (real body yaw rate limit measured ~1.5)
    approach: float = 0.40         # m before the end where the speed starts to drop
    v_min: float = 0.05            # m/s floor of that approach slow-down
    rotate_angle: float = math.radians(45)   # turn in place first if the carrot is further off than this
    rotate_w: float = 0.8          # rad/s for that turn
    rotate_done: float = math.radians(8)     # once turning, keep turning until the carrot is within this
    goal_tol: float = 0.03         # m: done when this close to the path end (or past it)
    wheel_max: float = 0.23        # m/s per wheel; >0: if v +- w*track/2 would exceed it, scale v and w
                                   # down together so the commanded arc (curvature) is kept. 0 = off

    def describe(self):
        if self.mode == 'fixed':
            return f'own-pp fixed L_d={self.ld:.2f}'
        return (f'own-pp curv L_d {self.ld_min:.2f}-{self.ld_max:.2f} k {self.k_lo:.1f}-{self.k_hi:.1f} '
                f'preview {self.preview:.2f}')


def path_curvature(xy):
    d = np.gradient(xy, axis=0)
    h = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    k = np.gradient(h) / STEP
    return np.convolve(k, np.ones(9) / 9, mode='same')    # 9 cm smoothing: ignore point-to-point noise


class PurePursuit:
    def __init__(self, xy, params=None):
        self.xy = np.asarray(xy, dtype=float)
        self.p = params or PPParams()
        self.ksigned = path_curvature(self.xy)
        self.kappa = np.abs(self.ksigned)
        self.idx = 0
        self.rotating = True       # allowed to turn in place only before it has started driving
        self.turning = False       # currently turning in place (hysteresis: start > rotate_angle, stop < rotate_done)
        self.done = False
        self.last = {}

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

    def step(self, x, y, yaw):
        """Return (v, w) for the robot pose; sets self.done at the end of the path."""
        p, xy = self.p, self.xy
        lo, hi = max(0, self.idx - 20), min(len(xy), self.idx + 150)
        d = np.hypot(xy[lo:hi, 0] - x, xy[lo:hi, 1] - y)
        i = lo + int(np.argmin(d))
        self.idx = max(self.idx, i)
        i = self.idx
        n = len(xy) - 1
        dist_end = math.hypot(xy[n, 0] - x, xy[n, 1] - y)
        remaining = (n - i) * STEP
        if dist_end < p.goal_tol or (i >= n - 1 and remaining < p.goal_tol + STEP):
            self.done = True
            self.last = dict(ld=math.nan, ka=math.nan, alpha=0.0, carrot=n)
            return 0.0, 0.0
        ld, ka = self.lookahead(i)
        # carrot: first point (from the closest one on) at least ld from the robot
        dd = np.hypot(xy[i:, 0] - x, xy[i:, 1] - y)
        far = np.nonzero(dd >= ld)[0]
        j = i + int(far[0]) if far.size else n
        cx, cy = xy[j]
        dc = max(math.hypot(cx - x, cy - y), 1e-3)
        alpha = math.atan2(cy - y, cx - x) - yaw
        alpha = math.atan2(math.sin(alpha), math.cos(alpha))
        self.last = dict(ld=ld, ka=ka, alpha=alpha, carrot=j)
        if self.rotating and (abs(alpha) > p.rotate_angle or (self.turning and abs(alpha) > p.rotate_done)):
            self.turning = True
            w = math.copysign(p.rotate_w, alpha)
            if abs(alpha) < math.radians(25):       # slow down near the end of the turn (dead time 63 ms)
                w *= max(0.3, abs(alpha) / math.radians(25))
            return 0.0, w
        self.rotating = False
        self.turning = False
        v = p.v if remaining > p.approach else max(p.v_min, p.v * remaining / p.approach)
        w = float(np.clip(v * 2.0 * math.sin(alpha) / dc, -p.w_max, p.w_max))
        if p.wheel_max > 0:
            need = abs(v) + abs(w) * 0.144          # fastest wheel, track 0.288 m
            if need > p.wheel_max:
                f = p.wheel_max / need
                v, w = v * f, w * f
        self.last['v'] = v
        return v, w
