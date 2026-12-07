"""When to stop the approach VLA and close the gripper (docs/teleop-masked-vla-plan.md).

The approach policy (joints 1-4, no gripper) is stopped when its commanded joints have *converged*: over the last
`window` steps every joint moved less than `settle` rad. Depth cannot tell when the object is between the jaws (the
D435 gives no depth that close), so convergence is the signal; the demonstrations pause about 0.5 s at the pre-grasp
pose to teach it.

Convergence right at the start (policy not moving yet, or hesitating) must not count, so the commanded pose must
also have left the start pose by at least `min_travel` rad on some joint. `max_steps` is a safety timeout.

    stop = ApproachStop(start_q)
    for each control step:
        q_cmd = policy(...)[:4]
        reason = stop.update(q_cmd)
        if reason: break           # "converged" -> close the gripper, "timeout" -> give up / retry
"""
from __future__ import annotations

from collections import deque

import numpy as np


class ApproachStop:
    def __init__(self, start_q, window=5, settle=0.02, min_travel=0.15, max_steps=150):
        """window: steps (5 = 0.5 s at 10 Hz). settle: rad, largest per-joint spread allowed inside the window.
        min_travel: rad, largest per-joint distance from the start pose needed before convergence counts.
        max_steps: timeout in steps (150 = 15 s at 10 Hz)."""
        self.start = np.asarray(start_q, float)[:4]
        self.window, self.settle, self.min_travel, self.max_steps = window, settle, min_travel, max_steps
        self.recent = deque(maxlen=window)
        self.steps = 0
        self.travelled = 0.0

    def update(self, q_cmd):
        """Feed one commanded pose (joints 1-4); returns None, "converged" or "timeout"."""
        q = np.asarray(q_cmd, float)[:4]
        self.recent.append(q)
        self.steps += 1
        self.travelled = max(self.travelled, float(np.max(np.abs(q - self.start))))
        if self.travelled >= self.min_travel and len(self.recent) == self.window:
            spread = np.ptp(np.stack(self.recent), axis=0)
            if float(np.max(spread)) < self.settle:
                return "converged"
        if self.steps >= self.max_steps:
            return "timeout"
        return None
