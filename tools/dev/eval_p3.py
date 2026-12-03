"""Compare a saved SLAM map with the Project 3 common map (walls from common_map.usda, objects from the README).

Usage: eval_p3.py MAP.yaml TRANSFORM.json COMMON_MAP.usda
"""
import json
import math
import re
import sys

import numpy as np
import yaml

meta = yaml.safe_load(open(sys.argv[1]))
T = json.load(open(sys.argv[2]))
usd = open(sys.argv[3]).read()
walls = []
idx = [(m.start(), m.group(1)) for m in re.finditer(r'def Cube "(\w+)"', usd)] + [(len(usd), None)]
for (a, name), (b, _) in zip(idx, idx[1:]):
    if name in ('Floor', 'StartZone'):
        continue
    body = usd[a:b]
    cx, cy, _ = map(float, re.search(r'xformOp:translate = \(([^)]*)\)', body).group(1).split(','))
    sx, sy, _ = map(float, re.search(r'xformOp:scale = \(([^)]*)\)', body).group(1).split(','))
    walls.append((name, cx, cy, sx, sy))
# LiDAR-visible objects (scan plane 0.13 m): bins (0.16 m tall) and the items on the stands; stands (0.07 m) are not
bins = [('BinCan', .225, 2.9, .196, .246), ('BinPet', .225, 2.4, .196, .246), ('BinPaper', .225, 1.9, .196, .246)]
items = [('Can', .7, 5.65, .053, .053), ('Pet', 3.73, 5.5, .065, .065), ('Paper', 3.75, .75, .055, .055)]
stands = [('Stand1', .7, 5.65, .205, .205), ('Stand2', 3.73, 5.5, .205, .205), ('Stand3', 3.75, .75, .205, .205)]
visible = walls + bins + items

raw = open(sys.argv[1].replace('.yaml', '.pgm'), 'rb').read()
parts = raw.split(maxsplit=4)
w, h = int(parts[1]), int(parts[2])
img = np.frombuffer(parts[4][-w * h:], np.uint8).reshape(h, w)
res, (ox, oy, _) = meta['resolution'], meta['origin']
c, s = math.cos(T['yaw']), math.sin(T['yaw'])


def to_world(mx, my):
    return T['tx'] + c * mx - s * my, T['ty'] + s * mx + c * my


def lookup(wx, wy):  # world -> map pixel value (205 unknown outside the image)
    dx, dy = wx - T['tx'], wy - T['ty']
    mx, my = c * dx + s * dy, -s * dx + c * dy
    col = np.floor((mx - ox) / res).astype(int)
    row = h - 1 - np.floor((my - oy) / res).astype(int)
    ok = (col >= 0) & (col < w) & (row >= 0) & (row < h)
    v = np.full(np.shape(wx), 205, np.uint8)
    v[ok] = img[row[ok], col[ok]]
    return v


def dist(px, py, boxes):
    best = np.full(np.shape(px), np.inf)
    for _, cx, cy, sx, sy in boxes:
        best = np.minimum(best, np.hypot(np.maximum(np.abs(px - cx) - sx / 2, 0), np.maximum(np.abs(py - cy) - sy / 2, 0)))
    return best


rows, cols = np.nonzero(img == 0)
wx, wy = to_world(ox + (cols + .5) * res, oy + (h - 1 - rows + .5) * res)
d = dist(wx, wy, visible)
print(f'occupied cells {len(d)}: distance to true surfaces median {np.median(d) * 100:.1f} cm, 95% {np.percentile(d, 95) * 100:.1f} cm, '
      f'max {d.max() * 100:.1f} cm, within 5 cm {np.mean(d < .05) * 100:.1f}%')
# ground-truth free floor: inside the outer walls, outside every wall/bin/stand footprint, 2.5 cm grid
g = .025
X, Y = np.meshgrid(np.arange(.015 + g / 2, 4.419, g), np.arange(.015 + g / 2, 6.319, g))
X, Y = X.ravel(), Y.ravel()
free_true = dist(X, Y, walls + bins + stands) > 0
v = lookup(X[free_true], Y[free_true])
area = free_true.sum() * g * g
print(f'true free floor {area:.2f} m2: mapped free {np.mean(v == 254) * 100:.1f}%, unknown {np.mean(v == 205) * 100:.1f}%, '
      f'marked occupied {np.mean(v == 0) * 100:.1f}%')
for name, cx, cy, sx, sy in stands:
    sxs, sys_ = np.meshgrid(np.linspace(cx - sx / 2 + .02, cx + sx / 2 - .02, 8), np.linspace(cy - sy / 2 + .02, cy + sy / 2 - .02, 8))
    sv = lookup(sxs.ravel(), sys_.ravel())
    print(f'{name} (70 mm, below the scan plane) footprint in map: free {np.mean(sv == 254) * 100:.0f}%, occupied {np.mean(sv == 0) * 100:.0f}%, unknown {np.mean(sv == 205) * 100:.0f}%')
# per-room coverage
rooms = {'space1 (x<1.46, y>4.9)': lambda x, y: (x < 1.46) & (y > 4.9), 'space2 (x>3.0, y>4.4)': lambda x, y: (x > 3.0) & (y > 4.4),
         'space3 (x>2.96, y<1.5)': lambda x, y: (x > 2.96) & (y < 1.5), 'start/bins (x<1.46, y<3.2)': lambda x, y: (x < 1.46) & (y < 3.2)}
for k, f in rooms.items():
    sel = free_true & f(X, Y)
    vv = lookup(X[sel], Y[sel])
    print(f'  {k:28s} mapped free {np.mean(vv == 254) * 100:5.1f}%')
