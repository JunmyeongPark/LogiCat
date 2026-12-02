"""Fit cylinders (standing / lying) and boxes to floor-object points, with size priors of our recycling items.

Everything is done in a floor frame built from the fitted floor plane (n, d): h = height above the floor,
(u, v) = position on the floor. Objects lie on the floor, so only two cylinder poses are possible (axis vertical or
axis horizontal at height r), and boxes sit on a face (top face parallel to the floor).

  standing cylinder: side points form a circle in (u, v)            -> RANSAC circle with radius prior
  lying cylinder:    sqrt(t^2 + (h - r)^2) = r across the axis      -> grid over axis angle, offset and radius
  box:               footprint = min-area rectangle, top = flat     -> dims checked against the prior (any face down)

fit_objects() tries all models, keeps the best one that explains >= `min_inliers` of the points, removes its inliers
and repeats on the rest, so touching objects (can next to a carton) come out separately. If nothing fits well (crushed
item, too few points) the cluster is returned as shape "unknown" with the median point as center.

Sizes in metres. Priors come from measurement where we have it (Coca-Cola / 솔의눈 cans standing: height 132-133 mm,
diameter ~54-58 mm, 2026-12-02 depth measurement) and from package specs otherwise (estimates).
"""
import numpy as np

PRIORS = {
    "can": dict(shape="cylinder", r=(0.026, 0.031), length=(0.127, 0.137)),
    "bottle": dict(shape="cylinder", r=(0.024, 0.031), length=(0.10, 0.17)),  # body only; neck/cap may be cut off
    "carton": dict(shape="box", dims=((0.034, 0.046), (0.048, 0.062), (0.088, 0.112))),  # sorted small..large (estimate)
}
CYL_R = (min(p["r"][0] for p in PRIORS.values() if p["shape"] == "cylinder"),
         max(p["r"][1] for p in PRIORS.values() if p["shape"] == "cylinder"))
CYL_L = (0.08, max(p["length"][1] for p in PRIORS.values() if p["shape"] == "cylinder") + 0.01)


def floor_frame(n):
    e1 = np.cross(n, [1.0, 0.0, 0.0])
    if np.linalg.norm(e1) < 0.1:
        e1 = np.cross(n, [0.0, 1.0, 0.0])
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(n, e1)


class Floor:
    def __init__(self, n, d):
        self.n, self.d = np.asarray(n, float), float(d)
        self.e1, self.e2 = floor_frame(self.n)

    def to_floor(self, P):
        h = P @ self.n + self.d
        foot = P - h[:, None] * self.n
        return np.c_[foot @ self.e1, foot @ self.e2], h

    def to_camera(self, uv, h):
        # foot point on the plane: u e1 + v e2 + p0, p0 = -d n (closest plane point to the camera)
        return uv[0] * self.e1 + uv[1] * self.e2 - self.d * self.n + h * self.n


def _circle3(p):
    a, b, c = p
    A = 2 * np.array([b - a, c - a])
    y = np.array([b @ b - a @ a, c @ c - a @ a])
    if abs(np.linalg.det(A)) < 1e-12:
        return None
    ctr = np.linalg.solve(A, y)
    return ctr, np.linalg.norm(a - ctr)


def fit_standing_cylinder(uv, h, tol, rng, iters=300):
    top = np.percentile(h, 98)
    side = h < top - 0.01
    if side.sum() < 10:
        return None
    s = uv[side]
    best = None
    for _ in range(iters):
        c = _circle3(s[rng.choice(len(s), 3, replace=False)])
        if c is None or not (CYL_R[0] <= c[1] <= CYL_R[1]):
            continue
        ctr, r = c
        dist = np.linalg.norm(uv - ctr, axis=1)
        inl = (np.abs(dist - r) < tol) | ((np.abs(h - top) < tol) & (dist < r + tol))
        k = inl.sum()
        if best is None or k > best[0]:
            best = (k, ctr, r, inl)
    if best is None:
        return None
    k, ctr, r, inl = best
    if not (CYL_L[0] <= top <= CYL_L[1]):
        return None
    return dict(shape="cylinder", pose="standing", center_uv=ctr, center_h=top / 2, r=r, length=top,
                axis_uv=None, inliers=inl)


def fit_lying_cylinder(uv, h, tol):
    best = None
    for th in np.radians(np.arange(0, 180, 5)):
        a = np.array([np.cos(th), np.sin(th)])
        b = np.array([-a[1], a[0]])
        s, t = uv @ a, uv @ b
        for r in np.linspace(CYL_R[0], CYL_R[1], 4):
            for c in np.linspace(t.min() - r, t.max() + r, 25):
                res = np.abs(np.sqrt((t - c) ** 2 + (h - r) ** 2) - r)
                inl = res < tol
                k = inl.sum()
                if best is None or k > best[0]:
                    best = (k, a, b, r, c, inl)
    k, a, b, r, c, inl = best
    s = uv @ a
    if inl.sum() < 10:
        return None
    s0, s1 = np.percentile(s[inl], [2, 98])
    if not (CYL_L[0] * 0.5 <= s1 - s0 <= CYL_L[1]):  # may be partly hidden, so only half the min length is required
        return None
    ctr = a * (s0 + s1) / 2 + b * c
    return dict(shape="cylinder", pose="lying", center_uv=ctr, center_h=r, r=r, length=s1 - s0, axis_uv=a,
                inliers=inl)


def fit_box(uv, h, tol):
    import cv2

    top = np.percentile(h, 95)
    (cx, cy), (w, l), ang = cv2.minAreaRect(uv.astype(np.float32))
    dims = sorted([w, l, top])
    prior = PRIORS["carton"]["dims"]
    if not all(lo * 0.6 <= x <= hi * 1.15 for x, (lo, hi) in zip(dims, prior)):  # partial views make sides look short
        return None
    th = np.radians(ang)
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    q = (uv - [cx, cy]) @ R
    half = np.array([w, l]) / 2
    on_top = (np.abs(h - top) < tol) & np.all(np.abs(q) < half + tol, axis=1)
    on_side = (np.min(np.abs(np.abs(q) - half), axis=1) < tol) & np.all(np.abs(q) < half + tol, axis=1) & (h < top + tol)
    inl = on_top | on_side
    return dict(shape="box", pose="flat", center_uv=np.array([cx, cy]), center_h=top / 2, dims=(w, l, top),
                axis_uv=R[:, 1] if l >= w else R[:, 0], inliers=inl)


def fit_one(uv, h, tol, rng):
    cands = [f for f in (fit_standing_cylinder(uv, h, tol, rng), fit_lying_cylinder(uv, h, tol), fit_box(uv, h, tol)) if f]
    if not cands:
        return None
    for f in cands:
        f["score"] = f["inliers"].mean()
    return max(cands, key=lambda f: f["score"])


def fit_objects(P, floor, tol=0.008, min_inliers=0.6, min_points=60, max_objects=4, rng=None):
    """P: N x 3 camera points of one detected cluster. Returns a list of fitted objects (dicts) and leftover mask."""
    rng = rng or np.random.default_rng(0)
    uv, h = floor.to_floor(P)
    keep = h > 0.005
    idx = np.flatnonzero(keep)
    out = []
    while len(idx) >= min_points and len(out) < max_objects:
        f = fit_one(uv[idx], h[idx], tol, rng)
        if f is None or f["score"] < (min_inliers if not out else 0.5):
            break
        f["point_idx"] = idx[f.pop("inliers")]
        f["center"] = floor.to_camera(f["center_uv"], f["center_h"])
        out.append(f)
        idx = np.setdiff1d(idx, f["point_idx"])
        if len(idx) < max(min_points, 0.15 * keep.sum()):
            break
    if not out:
        out.append(dict(shape="unknown", pose=None, score=0.0, center=np.median(P[keep] if keep.any() else P, 0),
                        point_idx=idx))
    return out


def describe(f):
    if f["shape"] == "cylinder":
        return f"cylinder {f['pose']} d{f['r'] * 2000:.0f} L{f['length'] * 1000:.0f} mm fit {f['score']:.2f}"
    if f["shape"] == "box":
        return "box " + "x".join(f"{x * 1000:.0f}" for x in f["dims"]) + f" mm fit {f['score']:.2f}"
    return "unknown shape"
