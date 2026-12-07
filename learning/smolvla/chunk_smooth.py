"""Turn an action chunk into a smooth joint path that continues the current motion and ends exactly on the chunk.

Discrete least squares over the remaining chunk steps (one value per 0.1 s step, per joint):

    minimise   sum_i |y_i - c_i|^2  +  lam * sum |third difference of [p2, p1, y_1 .. y_M]|^2
    subject to y_M = c_M                                   (end point: hard)

p2, p1 are the two goals already sent, so position and velocity carry over into the new path (no jump back when
a new chunk arrives), c_i are the chunk targets for the coming steps, and lam trades following the chunk's shape
against smoothness (jerk). One small linear solve (<1 ms) per chunk.

    from chunk_smooth import smooth_path
    path = smooth_path(prev2, prev1, chunk[k0:], lam=2.0)   # (M, 4); path[-1] == chunk[-1]
"""
from __future__ import annotations

import numpy as np


def smooth_path(prev2, prev1, pts, lam=2.0) -> np.ndarray:
    pts = np.asarray(pts, float)
    m = len(pts)
    if m <= 1:
        return pts.copy()
    n = m - 1                                   # free: y_1 .. y_{M-1}; y_M = pts[-1]
    # full sequence z = [p2, p1, y_1 .. y_{M-1}, end] = A @ y + B
    A = np.zeros((m + 2, n))
    A[2:2 + n] = np.eye(n)
    B = np.zeros((m + 2, pts.shape[1]))
    B[0], B[1], B[-1] = prev2, prev1, pts[-1]
    D = np.zeros((m - 1, m + 2))                # third differences
    for r in range(m - 1):
        D[r, r:r + 4] = (-1, 3, -3, 1)
    s = np.sqrt(lam)
    lhs = np.vstack([A[2:2 + n], s * (D @ A)])
    rhs = np.vstack([pts[:n] - B[2:2 + n], -s * (D @ B)])
    y = np.linalg.lstsq(lhs, rhs, rcond=None)[0]
    return np.vstack([y, pts[-1:]])
