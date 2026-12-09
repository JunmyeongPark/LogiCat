"""Offline: detect tags in a saved /detect capture after 2x cubic upscale (tags.py has no upscale); print id, side px, PnP range."""
import sys, cv2, numpy as np
from logicat_perception.tags import make_detector
d = sys.argv[1]; im = cv2.imread(d + '/color.jpg'); K = np.loadtxt(d + '/K.txt').reshape(3, 3)
im[:, 320:] = 0  # same right-half mask as the server
g = cv2.resize(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
c, ids, _ = make_detector()(g)
s = 0.024; obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], np.float32)
for ci, i in zip(c or [], [] if ids is None else ids.ravel()):
    p = ci.reshape(4, 2) / 2
    ok, rv, tv = cv2.solvePnP(obj, p, K, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    ang = np.degrees(np.arctan2(tv[0, 0], tv[2, 0]))  # + = tag right of the optical axis
    print(f"x2 id {i} side {np.linalg.norm(p[0]-p[1]):.1f}px range {np.linalg.norm(tv):.3f} m angle {ang:+.1f}")
if ids is None: print("x2 none")
