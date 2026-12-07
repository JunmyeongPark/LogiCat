#!/usr/bin/env python3
"""Geometry of saved real-maze maps without ground truth (PC).

For each map (map_saver .yaml + trinary .pgm, occupied = 0):
  frame      dominant wall direction (the angle that makes the wall-cell histograms sharpest)
  outer      the four outer walls: wall cells within BAND of the outermost histogram peaks, one line
             each (total least squares)
  thickness  per wall: 90th percentile of |distance to the line| x 2 (a clean one-cell wall gives about one
             cell; a doubled wall gives the gap between the two copies)
  bow        per wall: the wall is cut into 5 pieces along its length; the spread (max - min) of the
             pieces' mean offsets from the line. A bent wall or a bent corner shows up here
  corners    angle between neighbouring walls; side lengths between the line intersections
  inner      wall cells off the outer bands, grouped by 8-connectivity (partitions): length along their
             main axis and centre in the rectangle frame
Maps listed after the first are also aligned to the first (rotation candidates in 90 deg steps, then
trimmed ICP on wall cells) and compared: distance from each wall cell to the nearest wall cell of the first
map (median, 95th percentile), and differences of the side lengths.
Usage:  python3 map_geometry.py A.yaml [B.yaml ...] [--names a,b,...] [--out fig.png] [--band 0.15]
"""
import argparse
import math
import os

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import label
from scipy.spatial import cKDTree

C = ['#257de0', '#f47230', '#00b894']


def load(path):
    meta = yaml.safe_load(open(path))
    im = np.array(Image.open(os.path.join(os.path.dirname(path), meta['image'])))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    h = im.shape[0]
    r, c = np.nonzero(im < 50)
    pts = np.c_[ox + (c + 0.5) * res, oy + (h - r - 0.5) * res]
    free = int((im > 250).sum())
    return dict(path=path, im=im, res=res, origin=(ox, oy), pts=pts, rc=(r, c), free_m2=free * res * res)


def rot(p, a):
    c, s = math.cos(a), math.sin(a)
    return p @ np.array([[c, -s], [s, c]]).T


def dominant_angle(p, res):
    def score(a):
        q = rot(p, -a)
        s = 0.0
        for k in (0, 1):
            h, _ = np.histogram(q[:, k], bins=np.arange(q[:, k].min() - res, q[:, k].max() + 2 * res, res))
            s += float((h.astype(float) ** 2).sum())
        return s
    grid = np.radians(np.arange(0, 90, 0.25))
    a0 = grid[int(np.argmax([score(a) for a in grid]))]
    fine = a0 + np.radians(np.arange(-0.3, 0.3001, 0.02))
    return float(fine[int(np.argmax([score(a) for a in fine]))])


def fit_line(q):
    m = q.mean(0)
    _, _, vt = np.linalg.svd(q - m)
    d = vt[0]
    n = np.array([-d[1], d[0]])
    return m, d, n


def outer_walls(q, res, band):
    """q: points in the dominant frame. Returns dict side -> (mask, m, d, n)."""
    out = {}
    for k, (lo_name, hi_name) in ((0, ('left', 'right')), (1, ('bottom', 'top'))):
        x = q[:, k]
        h, e = np.histogram(x, bins=np.arange(x.min() - res, x.max() + 2 * res, res))
        strong = np.flatnonzero(h >= 0.3 * h.max())
        for name, i in ((lo_name, strong[0]), (hi_name, strong[-1])):
            # centre of mass of the peak neighbourhood
            sel = slice(max(i - 3, 0), i + 4)
            centre = float((h[sel] * 0.5 * (e[:-1] + e[1:])[sel]).sum() / h[sel].sum())
            mask = np.abs(x - centre) < band
            out[name] = mask
    # keep each wall's points inside the span of the perpendicular walls (drops the other walls' ends)
    lines = {}
    for name, mask in out.items():
        lines[name] = fit_line(q[mask])
    return out, lines


def intersect(l1, l2):
    m1, d1, _ = l1
    m2, d2, _ = l2
    a = np.c_[d1, -d2]
    t = np.linalg.solve(a, m2 - m1)
    return m1 + t[0] * d1


def analyse(mp, band):
    p = mp['pts']
    a = dominant_angle(p, mp['res'])
    q = rot(p, -a)
    masks, lines = outer_walls(q, mp['res'], band)
    corners = {('left', 'bottom'): None, ('bottom', 'right'): None, ('right', 'top'): None, ('top', 'left'): None}
    for k in corners:
        corners[k] = intersect(lines[k[0]], lines[k[1]])
    cl = list(corners.values())
    sides = {'bottom': np.linalg.norm(cl[1] - cl[0]), 'right': np.linalg.norm(cl[2] - cl[1]),
             'top': np.linalg.norm(cl[3] - cl[2]), 'left': np.linalg.norm(cl[0] - cl[3])}
    walls = {}
    for name in ('bottom', 'right', 'top', 'left'):
        m, d, n = lines[name]
        # restrict to the stretch between this wall's two corners
        ends = [c for k, c in corners.items() if name in k]
        t_end = sorted(float((c - m) @ d) for c in ends)
        sel = masks[name]
        qq = q[sel]
        t = (qq - m) @ d
        inside = (t > t_end[0] + 0.05) & (t < t_end[1] - 0.05)
        off = (qq[inside] - m) @ n
        tt = t[inside]
        pieces = np.array_split(np.argsort(tt), 5)
        means = [float(off[ix].mean()) for ix in pieces if len(ix)]
        walls[name] = dict(n=int(inside.sum()), thick=2 * float(np.percentile(np.abs(off), 90)),
                           rms=float(np.sqrt(np.mean(off ** 2))), bow=max(means) - min(means))
    ang = {}
    for k in corners:
        d1, d2 = lines[k[0]][1], lines[k[1]][1]
        ang[k] = math.degrees(math.acos(min(1.0, abs(float(d1 @ d2)))))
        ang[k] = 180 - ang[k] if ang[k] > 90 else ang[k]
    inner_mask = ~np.any(np.c_[[masks[s] for s in masks]].T, axis=1)
    inner = inner_parts(mp, inner_mask, q, cl)
    return dict(angle=a, q=q, masks=masks, lines=lines, corners=cl, sides=sides, walls=walls, corner_angles=ang,
                inner=inner)


def inner_parts(mp, inner_mask, q, cl):
    r, c = mp['rc']
    grid = np.zeros(mp['im'].shape, bool)
    grid[r[inner_mask], c[inner_mask]] = True
    lab, n = label(grid, structure=np.ones((3, 3)))
    idx = lab[r, c]
    x0, y0 = min(p[0] for p in cl), min(p[1] for p in cl)
    parts = []
    for k in range(1, n + 1):
        sel = idx == k
        if sel.sum() < 4:
            continue
        qq = q[sel]
        m, d, _ = fit_line(qq)
        t = (qq - m) @ d
        parts.append(dict(n=int(sel.sum()), length=float(t.max() - t.min() + mp['res']),
                          centre=(float(m[0] - x0), float(m[1] - y0))))
    return sorted(parts, key=lambda p: -p['length'])


def align(ref, mov, a_ref, a_mov):
    """Rigid transform taking mov's wall points onto ref's. Returns (R, t, residuals)."""
    tree = cKDTree(ref)
    best = None
    for k in range(4):
        a = a_ref - a_mov + k * math.pi / 2
        p = rot(mov, a)
        p = p - p.mean(0) + ref.mean(0)
        R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        t = ref.mean(0) - rot(mov, a).mean(0)
        for _ in range(40):
            dist, j = tree.query(p)
            keep = dist <= np.percentile(dist, 80)
            a_, b_ = p[keep], ref[j[keep]]
            ma, mb = a_.mean(0), b_.mean(0)
            u, _, vt = np.linalg.svd((a_ - ma).T @ (b_ - mb))
            dR = (u @ vt).T
            if np.linalg.det(dR) < 0:
                vt[-1] *= -1
                dR = (u @ vt).T
            dt = mb - dR @ ma
            p = p @ dR.T + dt
            R, t = dR @ R, dR @ t + dt
        dist, _ = tree.query(p)
        if best is None or np.median(dist) < np.median(best[2]):
            best = (R, t, dist)
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('maps', nargs='+')
    ap.add_argument('--names')
    ap.add_argument('--out')
    ap.add_argument('--band', type=float, default=0.15, help='m around each outer wall line')
    a = ap.parse_args()
    names = a.names.split(',') if a.names else [os.path.basename(m) for m in a.maps]
    maps = [load(m) for m in a.maps]
    res = [analyse(mp, a.band) for mp in maps]
    for nm, mp, r in zip(names, maps, res):
        s = r['sides']
        print(f'== {nm}: resolution {mp["res"] * 100:.0f} cm, wall cells {len(mp["pts"])}, free {mp["free_m2"]:.2f} m2')
        print(f'   outer: bottom {s["bottom"]:.3f}  right {s["right"]:.3f}  top {s["top"]:.3f}  left {s["left"]:.3f} m'
              f'  (opposite-side difference {abs(s["bottom"] - s["top"]) * 100:.1f} / {abs(s["left"] - s["right"]) * 100:.1f} cm)')
        print('   corner angles: ' + ', '.join(f'{k[0][0]}{k[1][0]} {v:.2f}' for k, v in r['corner_angles'].items())
              + '  deg from 90: max {:.2f}'.format(max(abs(90 - v) for v in r['corner_angles'].values())))
        for w, v in r['walls'].items():
            print(f'   {w:6} cells {v["n"]:3}  thickness(2 x p90) {v["thick"] * 100:5.1f} cm  rms {v["rms"] * 100:4.1f} cm'
                  f'  bow {v["bow"] * 100:4.1f} cm')
        print('   inner parts (length m @ centre from bottom-left corner): ' +
              ', '.join(f'{p["length"]:.2f} @ ({p["centre"][0]:.2f}, {p["centre"][1]:.2f})' for p in r['inner'][:4]))
    res[0]['R'], res[0]['t'] = np.eye(2), np.zeros(2)
    if len(maps) > 1:
        print('\n== alignment to', names[0])
        for nm, mp, r in zip(names[1:], maps[1:], res[1:]):
            R, t, dist = align(maps[0]['pts'], mp['pts'], res[0]['angle'], r['angle'])
            r['R'], r['t'] = R, t
            print(f'   {nm}: wall cell -> nearest {names[0]} wall cell: median {np.median(dist) * 100:.1f} cm, '
                  f'p95 {np.percentile(dist, 95) * 100:.1f} cm, within 3 cm {np.mean(dist <= 0.03) * 100:.0f} %, '
                  f'rotation {math.degrees(math.atan2(R[1, 0], R[0, 0])):.1f} deg')
            r['aligned'] = mp['pts'] @ R.T + t
    if a.out:
        plot(names, maps, res, a.out)


def plot(names, maps, res, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    if any(f.name == 'NanumGothic' for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family'] = 'NanumGothic'
    plt.rcParams['axes.unicode_minus'] = False
    n = len(maps) + (1 if len(maps) > 1 else 0)
    fig, ax = plt.subplots(1, n, figsize=(4.6 * n, 5.0))
    ax = np.atleast_1d(ax)
    a0 = res[0]['angle']

    def to_ref(r, pts):  # map frame of this map -> first map's frame, walls axis-aligned
        return rot(pts @ r['R'].T + r['t'], -a0)
    for i, (nm, mp, r) in enumerate(zip(names, maps, res)):
        a = ax[i]
        q = to_ref(r, mp['pts'])
        a.scatter(q[:, 0], q[:, 1], s=4, c='#191919', marker='s', linewidths=0)
        cl = to_ref(r, rot(np.array(r['corners'] + [r['corners'][0]]), r['angle']))
        a.plot(cl[:, 0], cl[:, 1], '-', color=C[0], lw=1, alpha=0.8)
        s = r['sides']
        worst = max(r['walls'].values(), key=lambda v: v['thick'])
        a.set_title(f'{nm}\n{s["bottom"]:.2f} × {s["left"]:.2f} m, 벽 두께 최대 {worst["thick"] * 100:.0f} cm', fontsize=10)
        a.set_aspect('equal')
        a.axis('off')
    if len(maps) > 1:
        a = ax[-1]
        for j, (nm, mp, r) in enumerate(zip(names, maps, res)):
            q = to_ref(r, mp['pts'])
            a.scatter(q[:, 0], q[:, 1], s=5, c=C[j % 3], marker='s', linewidths=0, alpha=1.0 if j == 0 else 0.7,
                      label=nm)
        a.set_title(f'겹쳐 보기 ({names[0]} 기준 정렬)', fontsize=10)
        a.set_aspect('equal')
        a.axis('off')
        a.legend(fontsize=8, loc='lower center', bbox_to_anchor=(0.5, -0.12), frameon=False, ncol=3)
    fig.tight_layout()
    fig.savefig(out, dpi=130, facecolor='white', bbox_inches='tight')
    print('plot ->', out)


if __name__ == '__main__':
    main()
