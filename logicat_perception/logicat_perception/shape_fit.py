"""Fit cylinders (standing / lying) and boxes to floor-object points, with size priors of our recycling items.

Everything is done in a floor frame built from the fitted floor plane (n, d): h = height above the floor,
(u, v) = position on the floor. Objects lie on the floor, so only two cylinder poses are possible (axis vertical or
axis horizontal at height r), and boxes sit on a face (top face parallel to the floor).

  standing cylinder: side points form a circle in (u, v)            -> RANSAC circle with radius prior
  lying cylinder:    sqrt(t^2 + (h - r)^2) = r across the axis      -> grid over axis angle, offset and radius
  box:               footprint = min-area rectangle, top = flat     -> dims checked against the prior (any face down)

fit_objects() tries all models, keeps the best one that explains >= `min_inliers` (40%) of the points, removes its inliers
and repeats on the rest, so touching objects (can next to a carton) come out separately. If nothing fits well (crushed
item, too few points) the cluster is returned as shape "unknown" with the median point as center.

Sizes in metres. Priors come from measurement where we have it (Coca-Cola / 솔의눈 cans standing: height 132-133 mm,
diameter ~54-58 mm, 2026-12-02 depth measurement) and from package specs otherwise (estimates).
"""
import numpy as np

PRIORS = {
    "can": dict(shape="cylinder", r=(0.023, 0.030), length=(0.127, 0.137)),  # fitted d48-55 mm (lying fits read ~48)
    "bottle": dict(shape="cylinder", r=(0.022, 0.030), length=(0.10, 0.17)),  # body only; neck/cap may be cut off
    "carton": dict(shape="box", dims=((0.034, 0.046), (0.050, 0.066), (0.110, 0.130))),  # sorted; measured 39 x 59-62 x 119-121 mm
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


def fit_standing_cylinder(uv, h, tol, rng, iters=300, tries=30):
    """Circle candidates by RANSAC over all points (side points lie on the circle, top points inside), best first; the
    first one that passes the checks wins. The top height comes from points inside the circle only, so stray points
    behind the object (background) cannot set it."""
    cands = []
    for _ in range(iters):
        c = _circle3(uv[rng.choice(len(uv), 3, replace=False)])
        if c is None or not (CYL_R[0] <= c[1] <= CYL_R[1]):
            continue
        dist = np.linalg.norm(uv - c[0], axis=1)
        cands.append((np.count_nonzero(np.abs(dist - c[1]) < tol), c))
    cands.sort(key=lambda x: -x[0])
    for _, (ctr, r) in cands[:tries]:
        f = _check_standing(uv, h, tol, ctr, r)
        if f is not None:
            return f
    return None


def _check_standing(uv, h, tol, ctr, r):
    dist = np.linalg.norm(uv - ctr, axis=1)
    inside = dist < r + tol
    if inside.sum() < 10:
        return None
    top = np.percentile(h[inside], 98)
    if not (CYL_L[0] <= top <= CYL_L[1]):
        return None
    at_top = np.abs(h - top) < tol
    spill = at_top & (dist > r + tol) & (dist < r + 0.025)
    if spill.sum() > 0.2 * max((at_top & inside).sum(), 1):  # the flat top continues past the circle: a box corner
        return None
    # A flat top that fills the circle but is elongated (carton: ~1.5) is not a cylinder. Only points well inside the
    # circle count (no side or neighbour points); a small top (bottle cap) is not checked.
    tp = uv[(dist < r - tol) & (np.abs(h - top) < 1.5 * tol)].astype(np.float32)
    if len(tp) >= 30:
        import cv2
        (_, _), (tw, tl), _ = cv2.minAreaRect(tp)
        if max(tw, tl) > 0.7 * 2 * (r - tol) and max(tw, tl) > 1.25 * max(min(tw, tl), 1e-6):
            return None
    inl = inside & (h < top + tol) & ((np.abs(dist - r) < tol) | (np.abs(h - top) < tol))
    res = np.where(h > top - 0.01, np.maximum(dist - r, 0), np.abs(dist - r))
    return dict(shape="cylinder", pose="standing", center_uv=ctr, center_h=top / 2, r=r, length=top,
                axis_uv=None, inliers=inl, residual=float(np.mean(np.minimum(res, 3 * tol))))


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
    res = np.abs(np.sqrt((uv @ b - c) ** 2 + (h - r) ** 2) - r)
    if inl.sum() < 10:
        return None
    s0, s1 = np.percentile(s[inl], [2, 98])
    if not (CYL_L[0] * 0.5 <= s1 - s0 <= CYL_L[1]):  # may be partly hidden, so only half the min length is required
        return None
    ctr = a * (s0 + s1) / 2 + b * c
    return dict(shape="cylinder", pose="lying", center_uv=ctr, center_h=r, r=r, length=s1 - s0, axis_uv=a,
                inliers=inl, residual=float(np.mean(np.minimum(res, 3 * tol))))


def fit_box(uv, h, tol):
    import cv2

    top = np.percentile(h, 95)
    # a box rests on a face, so its top face has the footprint's size; edge depth spray would inflate a rect of all points
    on_top_face = np.abs(h - top) < 1.5 * tol
    (cx, cy), (w, l), ang = cv2.minAreaRect(uv[on_top_face if on_top_face.sum() >= 30 else slice(None)].astype(np.float32))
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
    res = np.minimum(np.abs(h - top), np.min(np.abs(np.abs(q) - half), axis=1))
    return dict(shape="box", pose="flat", center_uv=np.array([cx, cy]), center_h=top / 2, dims=(w, l, top),
                axis_uv=R[:, 1] if l >= w else R[:, 0], angle=th, inliers=inl,
                residual=float(np.mean(np.minimum(res, 3 * tol))))


def occupied(f, uv, h, margin=0.015):
    """Points inside the fitted solid grown by `margin` (removes its stray side points before fitting the next item)."""
    if f["shape"] == "cylinder" and f["pose"] == "standing":
        return (np.linalg.norm(uv - f["center_uv"], axis=1) < f["r"] + margin) & (h < f["length"] + margin)
    if f["shape"] == "cylinder":
        a = f["axis_uv"]
        b = np.array([-a[1], a[0]])
        q = uv - f["center_uv"]
        return (np.abs(q @ a) < f["length"] / 2 + margin) & (np.hypot(q @ b, h - f["r"]) < f["r"] + margin)
    w, l, top = f["dims"]
    th = f["angle"]
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    q = (uv - f["center_uv"]) @ R
    return np.all(np.abs(q) < np.array([w, l]) / 2 + margin, axis=1) & (h < top + margin)


def fit_one(uv, h, tol, rng):
    cands = [f for f in (fit_standing_cylinder(uv, h, tol, rng), fit_lying_cylinder(uv, h, tol), fit_box(uv, h, tol)) if f]
    if not cands:
        return None
    for f in cands:
        f["score"] = f["inliers"].mean()
    best = max(f["score"] for f in cands)
    near = [f for f in cands if f["score"] >= best - 0.05]  # a partial view often fits several shapes
    shapes = {(f["shape"], f["pose"]) for f in near}
    # Tie-breaks look at the top face of the points the competing shapes explain, not of the whole cluster: with two
    # touching items (a standing can beside a lying carton) the cluster's top is both tops together and reads as a box.
    sel = np.logical_or.reduce([f["inliers"] for f in near])
    if sel.sum() >= 60:
        uv, h = uv[sel], h[sel]
    if ("box", "flat") in shapes and ("cylinder", "standing") in shapes:
        # both explain the points: look at the top face. Its convex hull fills ~1 of its min-area rect for a box,
        # pi/4 ~ 0.79 for a circle.
        # A non-square top (our carton: ~58 x 40 / 51 x 36 mm, ~1.4) is a box; for a square-ish top use how full the
        # rect is.
        top = top_face_stats(uv, h, tol)
        if top is not None:
            fill, aspect, short = top
            # top short side: standing cans 43-50 mm, cartons 28-39 mm (2026-12-10, carpet + desk scenes); from 74 deg
            # down a carton top (46 x 34) read aspect ~1.35 and fill 0.81, like a slanted can top (1.25-1.31)
            want = "box" if short <= 0.041 or aspect > 1.35 or fill > 0.9 else "cylinder"
            near = [f for f in near if f["shape"] == want] or near
    lying_cyl = [f for f in cands if (f["shape"], f["pose"]) == ("cylinder", "lying")]
    box = [f for f in cands if (f["shape"], f["pose"]) == ("box", "flat")]
    if lying_cyl and box and min(lying_cyl[0]["score"], box[0]["score"]) >= best - 0.10:
        # a lying box ~45 mm wide sits inside a ~25 mm radius cylinder's 8 mm tolerance (scores 0.99 vs 0.91): let the
        # top face decide over a wider margin for this pair
        near = [f for f in near if (f["shape"], f["pose"]) not in (("box", "flat"), ("cylinder", "lying"))] + lying_cyl + box
        shapes = {(f["shape"], f["pose"]) for f in near}
    if ("box", "flat") in shapes and ("cylinder", "lying") in shapes:
        # A box's top face is as wide as its footprint; a lying cylinder touches the top only along a narrow ridge.
        ratio = top_width_ratio(uv, h, tol)
        if ratio is not None:
            want = "box" if ratio > 0.75 else "cylinder"
            near = [f for f in near if f["shape"] == want] or near
    return min(near, key=lambda f: f["residual"])


def top_width_ratio(uv, h, tol):
    import cv2

    top = np.percentile(h, 95)
    tp = uv[np.abs(h - top) < 0.004].astype(np.float32)  # thin band: a cylinder's ridge stays narrow
    if len(tp) < 30:
        return None
    t_short = min(cv2.minAreaRect(tp)[1])
    a_short = min(cv2.minAreaRect(uv.astype(np.float32))[1])
    return t_short / a_short if a_short > 0 else None


def top_face_stats(uv, h, tol):
    """(hull area / min-area-rect area, rect long/short side, rect short side m) of the top-face points, or None."""
    import cv2

    top = np.percentile(h, 95)
    pts = uv[np.abs(h - top) < 1.5 * tol].astype(np.float32)
    if len(pts) < 30:
        return None
    hull = cv2.contourArea(cv2.convexHull(pts))
    (_, _), (w, l), _ = cv2.minAreaRect(pts)
    if min(w, l) <= 0:
        return None
    return hull / (w * l), max(w, l) / min(w, l), min(w, l)


def split_by_valley(uv, h, cell=0.005, rels=(0.7, 0.75, 0.8, 0.85, 0.9), min_share=0.15, min_points=30):
    """Labels splitting a cluster at the valley between items of about the same height lying side by side, or None.

    Points over rel x the cluster's top height, gridded on the floor, fall apart into one region per item when two
    items touch side by side (a lying can beside a lying carton: tops ~5 cm; the seam, blurred by the depth, still
    joins them at 0.8 and parts at 0.85 of the top, 2026-12-10). The levels in `rels` are tried from low to high; the
    first that gives two or more sizeable regions wins, and every point joins the nearest one. One region at every
    level (one item, or a tall item beside a low one) -> None, and the cluster is fitted as a whole."""
    import cv2

    top = np.percentile(h, 95)
    for rel in rels:
        hi = np.flatnonzero(h > rel * top)
        if len(hi) < 2 * min_points:
            return None
        g = np.floor((uv[hi] - uv[hi].min(0)) / cell).astype(int)
        img = np.zeros(g.max(0) + 1, np.uint8)
        img[g[:, 0], g[:, 1]] = 1
        n, lab = cv2.connectedComponents(img, connectivity=8)
        lab_pt = lab[g[:, 0], g[:, 1]]
        comps = [c for c in range(1, n) if (lab_pt == c).sum() >= max(min_points, min_share * len(hi))]
        if len(comps) >= 2:
            break
    else:
        return None
    seeds = [uv[hi[lab_pt == c]] for c in comps]
    d = np.stack([np.min(np.linalg.norm(uv[:, None] - s[None, :: max(1, len(s) // 200)], axis=2), 1) for s in seeds], 1)
    return d.argmin(1)


def fit_objects(P, floor, tol=0.008, min_inliers=0.4, min_points=60, max_objects=4, rng=None, split=True):
    """P: N x 3 camera points of one detected cluster. Returns a list of fitted objects (dicts) and leftover mask."""
    rng = rng or np.random.default_rng(0)
    uv, h = floor.to_floor(P)
    if split:
        keep0 = np.flatnonzero(h > 0.005)
        lab = split_by_valley(uv[keep0], h[keep0]) if len(keep0) >= 2 * min_points else None
        if lab is not None:   # side-by-side items: fit each part on its own (one straddling cylinder fitted both)
            out = []
            for c in np.unique(lab):
                part = keep0[lab == c]
                for f in fit_objects(P[part], floor, tol, min_inliers, min_points, max_objects, rng, split=False):
                    f["point_idx"] = part[f["point_idx"]]
                    out.append(f)
            return out
    keep = h > 0.005
    idx = np.flatnonzero(keep)
    out = []
    while len(idx) >= min_points and len(out) < max_objects:
        f = fit_one(uv[idx], h[idx], tol, rng)
        # the first shape may explain only part of a cluster (two touching items); the size priors keep this safe
        if f is None or f["score"] < (min_inliers if not out else 0.5):
            break
        inl = f.pop("inliers") | occupied(f, uv[idx], h[idx])
        f["point_idx"] = idx[inl]
        f["center"] = floor.to_camera(f["center_uv"], f["center_h"])
        f["long_axis_camera"] = long_axis_camera(f, floor)
        out.append(f)
        idx = idx[~inl]
        if len(idx) < max(min_points, 0.15 * keep.sum()):
            break
    if not out:
        out.append(dict(shape="unknown", pose=None, score=0.0, center=np.median(P[keep] if keep.any() else P, 0),
                        point_idx=idx))
    else:
        # A sizeable leftover that fits no shape (an item mostly hidden behind another or the jaw) is kept as unknown,
        # without the scraps that still hug an accepted shape.
        if len(idx):
            near = np.zeros(len(idx), bool)
            for f in out:
                near |= occupied(f, uv[idx], h[idx], margin=0.03)
            idx = idx[~near]
        if len(idx) >= max(min_points, 0.1 * keep.sum()):
            out.append(dict(shape="unknown", pose=None, score=0.0, center=np.median(P[idx], 0), point_idx=idx))
    return out


def long_axis_camera(f, floor):
    """Return the fitted object's undirected major-axis unit vector in camera optical coordinates, or None.

    Standing cylinders and boxes whose height is their longest dimension use the floor normal. Lying cylinders and
    boxes whose footprint contains their longest dimension use the fitted floor-plane axis. The sign is canonicalized
    for stable output; callers must still treat +/- as the same physical axis.
    """
    shape = f.get("shape")
    if shape == "cylinder":
        axis_uv = None if f.get("pose") == "standing" else f.get("axis_uv")
        if axis_uv is None:
            axis = floor.n.copy()
        else:
            axis_uv = np.asarray(axis_uv, float)
            axis = axis_uv[0] * floor.e1 + axis_uv[1] * floor.e2
    elif shape == "box":
        w, l, top = f["dims"]
        if top >= max(w, l):
            axis = floor.n.copy()
        else:
            axis_uv = np.asarray(f["axis_uv"], float)
            axis = axis_uv[0] * floor.e1 + axis_uv[1] * floor.e2
    else:
        return None
    norm = np.linalg.norm(axis)
    if norm < 1e-9:
        return None
    axis = axis / norm
    first = np.flatnonzero(np.abs(axis) > 1e-9)
    if len(first) and axis[first[0]] < 0:
        axis = -axis
    return axis.tolist()


def outline_points(f, floor, n=24):
    """3D camera points on the fitted solid's outline (for projecting a full bbox, floor contact included)."""
    if f["shape"] == "box":
        w, l, top = f["dims"]
        th = f["angle"]
        R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
        corners = [f["center_uv"] + R @ np.array([sx * w / 2, sy * l / 2]) for sx in (-1, 1) for sy in (-1, 1)]
        return np.array([floor.to_camera(c, hh) for c in corners for hh in (0.0, top)])
    if f["shape"] == "cylinder" and f["pose"] == "standing":
        ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
        ring = [f["center_uv"] + f["r"] * np.array([np.cos(t), np.sin(t)]) for t in ang]
        return np.array([floor.to_camera(c, hh) for c in ring for hh in (0.0, f["length"])])
    if f["shape"] == "cylinder":
        a = f["axis_uv"]
        b = np.array([-a[1], a[0]])
        ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
        pts = []
        for s in (-f["length"] / 2, f["length"] / 2):
            for t in ang:
                pts.append(floor.to_camera(f["center_uv"] + a * s + b * f["r"] * np.cos(t), f["r"] + f["r"] * np.sin(t)))
        return np.array(pts)
    return None


def class_likelihood(f, classes):
    """Soft shape/size evidence per class, multiplied into the language-path probabilities. Deliberately mild: it only
    breaks ties where the shape clearly says something; crushed or unknown shapes give no evidence (all 1)."""
    L = {c: 1.0 for c in classes}
    if f is None or f.get("shape") in (None, "unknown"):
        return L
    if f["shape"] == "cylinder":
        if 0.12 <= f["length"] <= 0.145:
            L.update(can=1.0, bottle=0.8, carton=0.2)
        elif f["length"] > 0.145:
            L.update(can=0.3, bottle=1.0, carton=0.2)
    elif f["shape"] == "box" and f["score"] >= 0.95:  # flat faces fit cleanly: a real box, not a crushed can
        dims = sorted(f["dims"])
        if all(lo * 0.8 <= x <= hi * 1.15 for x, (lo, hi) in zip(dims, PRIORS["carton"]["dims"])):
            L.update(can=0.4, bottle=0.4, carton=1.0)
    return {c: L.get(c, 1.0) for c in classes}


def describe(f):
    if f["shape"] == "cylinder":
        return f"cylinder {f['pose']} d{f['r'] * 2000:.0f} L{f['length'] * 1000:.0f} mm fit {f['score']:.2f}"
    if f["shape"] == "box":
        return "box " + "x".join(f"{x * 1000:.0f}" for x in f["dims"]) + f" mm fit {f['score']:.2f}"
    return "unknown shape"
