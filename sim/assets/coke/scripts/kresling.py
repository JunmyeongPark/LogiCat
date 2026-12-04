"""Crush the can into flat facets with sharp creases (Kresling buckling, what real twisted/crushed cans show).
A crushed zone of the side wall is a stack of n-gon rings. Between two consecutive rings the wall becomes
the flat triangles (B_k, B_k+1, T_k) / (B_k+1, T_k+1, T_k); every wall point is mapped piecewise-affinely
by its rest (angle, height), so facets are planar and creases sharp, and the label (UVs) folds with them.
Each ring has a rest height, a twist angle, a radius scale (< 1 = waist pulled in) and a new height.
Below the zone nothing moves; above it everything (lid, tab) moves rigidly with the top ring.
Within BLEND mm outside the zone the round wall blends into the polygon.
Ring vertices get random jitter (angle, radius, height) so no two crushes look alike.
Run with IsaacSim_venv python. Reads crumple_rest.npz, writes crumple_<tag>_k.npz.
Usage: python kresling.py <work_dir> [tag ...]"""
import sys, numpy as np

W_DIR, *ONLY = sys.argv[1:]
R, BLEND = 26.5, 6.0
J_ANG, J_R, J_Z = 0.08, 0.12, 2.0          # inner-ring jitter: rad, fraction of R, mm
BUMP = 0.8                                  # mm, low-frequency waviness of the facets
# smooth organic crumple added on top of the facets: tag -> [(cage npz tag, weight, 'xy' | 'xyz')]
# (displacement of the smooth cage result; 'xy' drops its height change so it does not double the squash)
MIX = {'t0': [('c1', 1.0, 'xyz')], 't1': [('c2', 0.8, 'xy')], 't2': [('c3', 0.5, 'xy')], 't3': [('c2', 0.7, 'xy')]}
# tag: zones (bottom-up, non-overlapping incl. BLEND): n, phase_deg,
#      rings[(z_rest, twist_deg, r_scale, z_new[, (dx, dy) center shift mm])], opts
# opts: side=(dir_deg, k) inner rings collapse mostly toward dir (k=1: far side stays round),
#       tilt=(dir_deg, deg) top ring and everything above tilt down toward dir
VARIANTS = {
    't0': [(6, 20, [(35, 0, 1.0, 35), (65, 18, 0.84, 58), (95, 36, 1.0, 82)], dict(side=(120, .6), tilt=(120, 5)))],
    't1': [(5, 10, [(30, 0, 1.0, 30), (62, 30, 0.62, 50), (100, 60, 1.0, 74)], dict(side=(0, .9), tilt=(0, 12)))],
    't2': [(4, 0, [(28, 0, 1.0, 28), (60, 38, 0.55, 44), (98, 75, 1.0, 64)], dict(side=(200, .8), tilt=(200, 18)))],
    't3': [(5, 0, [(14, 0, 1.0, 14), (38, 32, 0.5, 19), (62, 64, 1.0, 24)], dict(side=(90, .7), tilt=(90, 8))),
           (5, 30, [(74, 0, 1.0, 74), (93, -34, 0.48, 79), (112, -68, 1.0, 84)], dict(side=(250, .8), tilt=(250, 14)))],
}


def rot(p, a):
    c, s = np.cos(a), np.sin(a)
    return np.c_[c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1], p[:, 2]]


def make_rings(n, ph, rings, rng, side=None):
    out = []
    for i, (zr, tw, rs, zn, *sh) in enumerate(rings):
        end = i in (0, len(rings) - 1)         # end rings meet the round wall: keep them regular
        dx, dy = sh[0] if sh else (0, 0)
        a = np.radians(ph + tw) + 2 * np.pi * np.arange(n) / n + (0 if end else rng.normal(0, J_ANG, n))
        k_side = 1.0
        if side and not end:                    # depth (1 - rs) applied fully toward dir, (1 - k) of it opposite
            k_side = 1 - side[1] * 0.5 * (1 - np.cos(a - np.radians(side[0])))
        r = R * (1 if end else (1 - (1 - rs) * k_side) * (1 + rng.normal(0, J_R, n)))
        z = zn + (np.zeros(n) if end else rng.normal(0, J_Z, n))
        out.append(np.c_[r * np.cos(a) + dx, r * np.sin(a) + dy, z])
    return out


def tilt_mat(dir_deg, deg):
    a, t = np.radians(dir_deg), np.radians(deg)
    ax = np.array([-np.sin(a), np.cos(a), 0.0])            # horizontal, perpendicular to dir
    K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
    return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * K @ K   # Rodrigues; positive t lowers the dir side


def band_map(th, s, n, ph, Rb, Rt):
    """rest angle th (frame of the zone phase) and s in [0,1] -> point on the flat triangles between rings"""
    u = np.mod(th - np.radians(ph), 2 * np.pi) / (2 * np.pi / n)
    k = np.floor(u).astype(int) % n
    f = u - np.floor(u)
    k1 = (k + 1) % n
    lo = (f + s) <= 1
    w = np.where(lo[:, None], np.c_[1 - f - s, f, s, np.zeros_like(f)],
                 np.c_[np.zeros_like(f), 1 - s, 1 - f, f + s - 1])
    return w[:, :1] * Rb[k] + w[:, 1:2] * Rb[k1] + w[:, 2:3] * Rt[k] + w[:, 3:] * Rt[k1]


def deform(p, zones, rng):
    out = p.copy()
    z, th, rad = p[:, 2], np.arctan2(p[:, 1], p[:, 0]), np.hypot(p[:, 0], p[:, 1])
    rot_acc, dz_acc = 0.0, 0.0
    tilts = []
    done = np.zeros(len(p), bool)
    for n, ph, rings, *opt in zones:
        opt = opt[0] if opt else {}
        rr = make_rings(n, ph, rings, rng, opt.get('side'))
        Tm = tilt_mat(*opt['tilt']) if 'tilt' in opt else np.eye(3)
        piv = np.array([0, 0, rings[-1][3]])
        rr[-1] = (rr[-1] - piv) @ Tm.T + piv
        rng_b = np.random.default_rng(int(rng.integers(1 << 30)))
        for r_ in rr:                                   # zone frame -> world: motion of zones below
            r_[:] = rot(r_, rot_acc)
            r_[:, 2] -= dz_acc
        zr = [r[0] for r in rings]
        top_rot = np.radians(rings[-1][1])
        top_dz = rings[-1][0] - rings[-1][3]

        def rigid(q, a, dz, tilt=False):
            q = rot(q, a)
            q[:, 2] -= dz
            if tilt:
                pv = piv.copy(); pv[2] -= dz_acc
                q = (q - pv) @ Tm.T + pv
            return q

        # below the zone, blending into the bottom polygon near it
        m = ~done & (z < zr[0])
        q = rigid(p[m], rot_acc, dz_acc)
        wb = np.clip((z[m] - (zr[0] - BLEND)) / BLEND, 0, 1)[:, None]
        poly = band_map(th[m], np.zeros(m.sum()), n, ph, rr[0], rr[1])
        poly[:, :2] *= (rad[m] / R)[:, None]
        poly[:, 2] = q[:, 2]
        out[m] = (1 - wb) * q + wb * poly
        done |= m
        # inside: ring pair by ring pair, plus gentle waviness that vanishes at the zone ends
        for j in range(len(rings) - 1):
            m = ~done & (z <= zr[j + 1])
            q = band_map(th[m], (z[m] - zr[j]) / (zr[j + 1] - zr[j]), n, ph, rr[j], rr[j + 1])
            t = (z[m] - zr[0]) / (zr[-1] - zr[0])
            wave = np.sin(np.pi * t) * sum(rng_b.normal() * np.sin(fa * th[m] + fz * t * np.pi + rng_b.uniform(0, 6.3))
                                           for fa, fz in ((2, 1), (3, 2), (1, 3))) / 3
            rc = q[:, :2] - (q[:, :2].mean(0) if len(q) else 0)
            q[:, :2] += BUMP * wave[:, None] * rc / (np.linalg.norm(rc, axis=1, keepdims=True) + 1e-9)
            out[m] = q
            done |= m
        # just above: rigid with the top ring, blending from the top polygon
        m = ~done & (z < zr[-1] + BLEND)
        q = rigid(p[m], rot_acc + top_rot, dz_acc + top_dz, tilt=True)
        wb = (1 - (z[m] - zr[-1]) / BLEND)[:, None]
        poly = band_map(th[m], np.ones(m.sum()), n, ph, rr[-2], rr[-1])
        poly[:, :2] *= (rad[m] / R)[:, None]
        poly[:, 2] = q[:, 2]
        out[m] = (1 - wb) * q + wb * poly
        done |= m
        rot_acc += top_rot
        dz_acc += top_dz
        tilts.append((Tm, piv - [0, 0, dz_acc - top_dz]))
    m = ~done
    q = rot(p[m], rot_acc)
    q[:, 2] -= dz_acc
    for Tm_, pv in tilts:
        q = (q - pv) @ Tm_.T + pv
    out[m] = q
    return out


def vnormals(v, cnt, idx):
    off = np.r_[0, np.cumsum(cnt)[:-1]]
    fn = np.zeros((len(cnt), 3))
    for t in range(1, cnt.max() - 1):
        mm = cnt > t + 1
        a, b, c = v[idx[off[mm]]], v[idx[off[mm] + t]], v[idx[off[mm] + t + 1]]
        fn[mm] += np.cross(b - a, c - a)
    vn = np.zeros_like(v)
    np.add.at(vn, idx, np.repeat(fn, cnt, axis=0))
    return vn / (np.linalg.norm(vn, axis=1, keepdims=True) + 1e-12)


rest = dict(np.load(f'{W_DIR}/crumple_rest.npz'))
for tag, zones in VARIANTS.items():
    if ONLY and tag not in ONLY:
        continue
    d = dict(rest)
    for k in ('geo', 'tab', 'score'):
        rng = np.random.default_rng(sum(map(ord, tag)))   # same ring jitter for every part
        d[k + '__v'] = deform(rest[k + '__v'], zones, rng)
        for src, w, mode in MIX.get(tag, []):
            dv = np.load(f'{W_DIR}/crumple_{src}.npz')[k + '__v'] - rest[k + '__v']
            if mode == 'xy':
                dv[:, 2] = 0
            d[k + '__v'] += w * dv
        d[k + '__n'] = vnormals(d[k + '__v'], d[k + '__cnt'], d[k + '__idx'])[d[k + '__idx']]
    np.savez(f'{W_DIR}/crumple_{tag}_k.npz', **d)
    print(tag, 'bbox mm', np.round(d['geo__v'].max(0) - d['geo__v'].min(0), 1))
