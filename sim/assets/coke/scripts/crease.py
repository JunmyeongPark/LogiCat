"""Sharp folds only where the crumple actually folds (IsaacSim_venv python: numpy + scipy).
Two deformations of the same mesh are blended:
  smooth = cage Catmull-Clark smoothed once (clean panels, but folds rounded off)
  raw    = original 704-vertex cage (folds sharp, but every cage edge shows as a facet)
Fold lines = cage edges whose dihedral angle changed by more than T degrees during crumpling.
Near those lines (within R mm, measured in REST space) the raw result is used, elsewhere the smooth one,
so panels stay smooth and only the real folds get crisp. Where raw and smooth disagree by more than
GUARD mm (raw cage overstretched, e.g. the lid of the twisted can) the smooth result is kept.
Usage: python crease.py <work_dir> <tag>...  reads crumple_<tag>.npz + crumple_<tag>_raw.npz, writes crumple_<tag>_cr.npz"""
import os, sys, numpy as np
from scipy.spatial import cKDTree

W_DIR, *TAGS = sys.argv[1:]
T, R, GUARD = (float(os.environ.get(k, v)) for k, v in (('T', 25.0), ('R', 3.0), ('GUARD', 4.0)))
rest = np.load(f'{W_DIR}/crumple_rest.npz')
p0 = rest['geo__v']
tree0 = cKDTree(p0)


def vnormals(v, cnt, idx):
    off = np.r_[0, np.cumsum(cnt)[:-1]]
    fn = np.zeros((len(cnt), 3))
    for t in range(1, cnt.max() - 1):            # fan triangulation, area weighted
        m = cnt > t + 1
        a, b, c = v[idx[off[m]]], v[idx[off[m] + t]], v[idx[off[m] + t + 1]]
        fn[m] += np.cross(b - a, c - a)
    vn = np.zeros_like(v)
    np.add.at(vn, idx, np.repeat(fn, cnt, axis=0))
    return vn / (np.linalg.norm(vn, axis=1, keepdims=True) + 1e-12)


def cage_edges(faces):
    """interior edges -> (v0, v1, faceA, faceB)"""
    seen = {}
    for fi, f in enumerate(faces):
        f = [i for i in f if i >= 0]
        for a, b in zip(f, f[1:] + f[:1]):
            seen.setdefault((min(a, b), max(a, b)), []).append(fi)
    return np.array([(a, b, fs[0], fs[1]) for (a, b), fs in seen.items() if len(fs) == 2])


def face_normals(v, faces):
    n = np.zeros((len(faces), 3))
    for k in range(4):                           # Newell's method, works for tris (padded -1) and quads
        a, b = faces[:, k], faces[:, (k + 1) % 4]
        b = np.where(b < 0, faces[:, 0], b)
        ok = a >= 0
        va, vb = v[a], v[b]
        n[ok] += np.cross(va, vb)[ok]
    return n / (np.linalg.norm(n, axis=1, keepdims=True) + 1e-12)


faces = rest['cage__faces']
E = cage_edges(faces)
c0 = rest['cage__v']
fn0 = face_normals(c0, faces)
ang0 = np.degrees(np.arccos(np.clip((fn0[E[:, 2]] * fn0[E[:, 3]]).sum(1), -1, 1)))

for tag in TAGS:
    sm = dict(np.load(f'{W_DIR}/crumple_{tag}.npz'))
    raw = np.load(f'{W_DIR}/crumple_{tag}_raw.npz')
    fn1 = face_normals(sm['cage__v'], faces)
    ang1 = np.degrees(np.arccos(np.clip((fn1[E[:, 2]] * fn1[E[:, 3]]).sum(1), -1, 1)))
    fold = E[np.abs(ang1 - ang0) > T]
    mask = np.zeros(len(p0))
    if len(fold):
        a, b = c0[fold[:, 0]], c0[fold[:, 1]]
        s = np.linspace(0, 1, 12)[:, None, None]
        pts = (a + (b - a) * s).reshape(-1, 3)                    # points along fold edges, rest space
        dist = cKDTree(pts).query(p0)[0]
        mask = np.clip(1 - dist / R, 0, 1)
        mask = mask[tree0.query(p0, 8)[1]].mean(1)                # soften the blend boundary a little
    diff = raw['geo__v'] - sm['geo__v']
    mask *= np.linalg.norm(diff, axis=1) < GUARD
    sm['geo__v'] = sm['geo__v'] + mask[:, None] * diff
    sm['geo__n'] = vnormals(sm['geo__v'], sm['geo__cnt'], sm['geo__idx'])[sm['geo__idx']]
    np.savez(f'{W_DIR}/crumple_{tag}_cr.npz', **sm)
    print(tag, 'fold edges', len(fold), '/', len(E), 'sharpened %.0f%% of verts' % (100 * (mask > 0.05).mean()))
