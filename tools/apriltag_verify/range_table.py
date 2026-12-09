"""Re-run tag detection on every saved range-test frame, native and 2x cubic upscale, and print one row per frame.
Frames are matched to stops.csv rows by time (each stop_measure shot = one /detect capture)."""
import csv, datetime, glob, os, cv2, numpy as np
from logicat_perception.tags import make_detector, find_tags

det = make_detector()
s = 0.024; OBJ = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)

def detect(im, K, scale):
    g = cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)
    if scale > 1: g = cv2.resize(g, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    c, ids, _ = det(g)
    if ids is None: return None
    for ci, i in zip(c, ids.ravel()):
        if i in (30, 31, 32):
            p = ci.reshape(4, 2) / scale
            _, _, tv = cv2.solvePnP(OBJ, p, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            return int(i), float(np.linalg.norm(tv)), float(np.linalg.norm(p[0] - p[1]))
    return None

dirs = sorted(glob.glob('2026-12-09/17*/'), key=lambda d: float(os.path.basename(d[:-1]).replace('_', '.')))
stamps = np.array([float(os.path.basename(d[:-1]).replace('_', '.')) for d in dirs])
rows = list(csv.DictReader(open('stops.csv')))
# local-time -> epoch offset from a row whose capture dir is known
ref = next(r for r in rows if r['save'])
t = lambda r: datetime.datetime.strptime('2026-12-09 ' + r['time'], '%Y-%m-%d %H:%M:%S').timestamp()
off = float(os.path.basename(ref['save'].rstrip('/')).replace('_', '.')) - t(ref)
print('label,shot,pose,dir,native,native_range,native_px,x2,x2_range,x2_px')
for r in rows:
    if not r['label'].startswith(('up_', 'bl_', 'rng_', 'app_', 'far_')): continue
    e = t(r) + off; i = np.searchsorted(stamps, e + 1.5) - 1
    if i < 0 or e - stamps[i] > 6: continue
    d = dirs[i]; im = cv2.imread(d + 'color.jpg'); K = np.loadtxt(d + 'K.txt').reshape(3, 3)
    pose = 'look' if ('look' in r['label'] or r['label'].startswith('bl_')) else 'up'
    n, x = detect(im, K, 1), detect(im, K, 2)
    f = lambda v: f"{v[0]},{v[1]:.3f},{v[2]:.1f}" if v else "none,,"
    print(f"{r['label']},{r['shot']},{pose},{os.path.basename(d[:-1])},{f(n)},{f(x)}")
