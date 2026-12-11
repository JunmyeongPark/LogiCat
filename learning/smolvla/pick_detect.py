"""Target choice and second looks of learning/smolvla/robot_run.py --detect (integ.sh, the 2026-12-10 trials), for
pick_server.py on the mission stack: the same thresholds, filters and look poses, applied to /detect results
(logicat_interfaces/Detection) instead of FloorClassifier output.

What differs from robot_run.detect_target is only what the mission needs: no class/pose menu (the class and pose come
from the goal, or the nearest object of any class when the goal names none), and joints/frames come from ROS.
"""
import math

import numpy as np

# robot_run.py: a wrong target is worse than a missed one. Whole objects need the class at >= DETECT_MIN_PROB; a
# partial one (cut by the image edge or the jaw mask) only counts with >= PARTIAL_OK_PROB, a known pose and a size
# that fits (detect_server turns a size misfit into "unknown").
DETECT_MIN_PROB = 0.6
PARTIAL_OK_PROB = 0.9
CLASSES = ("can", "bottle", "carton")
POSTURE_UNKNOWN, POSTURE_STANDING, POSTURE_LYING = 0, 1, 2

SCAN_X = -0.030        # base_scan in base_link (URDF scan_joint; beam 142.5 mm above the floor)
WALL_LEN = 0.12        # m: a LiDAR cluster longer than this at the object is a wall box (205 x 70), not a bottle (~0.06)

# Second looks (robot_run.py): joints 2-4 from the detection pose; joint1 to the object.
LOOK_DOWN = (-0.42, -0.80, 2.02)
ROBOT_FRONT, ROBOT_HALF_W = 0.07, 0.18   # base_link: centred inside = the robot's own plates
LOOK_UP_J4 = -0.25        # wrist up from the observation pose: objects cut at the top edge come down into the image
LOOK_ASIDE = 0.25         # rad past the object (joint1 to its right): it shows left of the jaw
SCAN = ((-0.30, None), (-0.30, LOOK_DOWN))   # nothing in sight: joint1 right, then the same with the camera down
LOOK_MAX_RANGE = 0.42     # m from the joint1 axis: a second look only for objects the arm could pick


def lidar_reject(scan, xy, near=0.10, gap=0.04):
    """Why the LiDAR says the object at base_link `xy` is a wall (None = fine). robot_run.lidar_reject."""
    if scan is None:
        return None
    r = np.asarray(scan.ranges, float)
    ang = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
    pts = np.c_[r[ok] * np.cos(ang[ok]) + SCAN_X, r[ok] * np.sin(ang[ok])]
    if not len(pts):
        return None
    d = np.linalg.norm(pts - np.asarray(xy[:2]), axis=1)
    if d.min() > near:
        return None
    cluster, frontier = {int(d.argmin())}, [int(d.argmin())]
    while frontier:
        i = frontier.pop()
        for j in np.flatnonzero(np.linalg.norm(pts - pts[i], axis=1) < gap):
            if int(j) not in cluster:
                cluster.add(int(j))
                frontier.append(int(j))
    c = pts[sorted(cluster)]
    length = float(np.max(np.linalg.norm(c[:, None] - c[None], axis=2)))
    return f"LiDAR line {length * 100:.0f} cm long there (wall box)" if length > WALL_LEN else None


def look_for(bbox, shape_hw=(480, 640)):
    """'side' (left/right edge -> turn joint1), 'up' (top edge) or 'down' (bottom edge or the jaw mask)."""
    x1, y1, x2, y2 = bbox
    h, w = shape_hw
    if x1 <= 0 or x2 >= w:
        return "side"
    if y1 <= 0:
        return "up"
    return "down"


def j1_range(base, j1_x):
    return math.atan2(base[1], base[0] - j1_x), math.hypot(base[0] - j1_x, base[1])


class TargetSearch:
    """robot_run.detect_target's decision loop, one detection at a time.

    step(dets, bases, q4, scan) -> ("target", info) | ("look", (yaw, q234), why) | ("none", why)
    dets: Detection messages, bases: their base_link xyz (from the joints of that detection), q4: those joints.
    cls / pose: wanted class and pose ("" = any class, nearest first; pose only ranks).
    """

    def __init__(self, q_home, j1_x, cls="", pose="", max_looks=2, log=print):
        self.q_home = np.asarray(q_home, float)
        self.j1_x, self.cls, self.pose, self.max_looks, self.log = j1_x, cls, pose, max_looks, log
        self.looks, self.scanned, self.want = 0, 0, None

    def prob(self, d, cls):
        return float(d.confidence) if d.object_class == cls else 0.0

    def step(self, dets, bases, q4, scan):
        best, partials = None, []
        for i, (d, base) in enumerate(zip(dets, bases)):
            if d.object_class.startswith("bin"):
                continue
            cls = self.cls or (d.object_class if d.object_class in CLASSES else "")
            p = self.prob(d, cls) if cls else 0.0
            if base[0] < ROBOT_FRONT and abs(base[1]) < ROBOT_HALF_W:
                self.log(f"  [{i}] skipped: the robot's own body (base x {base[0]:.2f} m)")
                continue
            wall = lidar_reject(scan, base)
            dp = {POSTURE_STANDING: "standing", POSTURE_LYING: "lying"}.get(d.posture)
            if d.partial and not (p >= PARTIAL_OK_PROB and dp is not None):
                if not wall and j1_range(base, self.j1_x)[1] <= LOOK_MAX_RANGE:
                    partials.append((p, i, base, look_for(d.bbox)))
                self.log(f"  [{i}] skipped: partial (cut by the image edge or the gripper mask)")
                continue
            if not cls or dp is None or p < DETECT_MIN_PROB:
                continue
            if wall:
                self.log(f"  [{i}] skipped: not a {cls} ({wall})")
                continue
            rng = j1_range(base, self.j1_x)[1]
            # robot_run: highest probability, the wanted pose first; with no class asked: the nearest
            score = (p if self.cls else -rng) + (1.0 if self.pose and dp == self.pose else 0.0)
            if best is None or score > best[0]:
                best = (score, i, p, dp, cls, base)
        if best is None and self.want is None and not partials and self.scanned < len(SCAN):
            dj1, q234 = SCAN[self.scanned]
            self.scanned += 1
            q234 = tuple(self.q_home[1:]) if q234 is None else q234
            return "look", (float(self.q_home[0] + dj1), q234), \
                f"nothing in sight (behind the jaw?): scanning ({self.scanned}/{len(SCAN)})"
        if best is None and self.want is not None and self.looks < self.max_looks:
            yaw = math.atan2(self.want[1], self.want[0] - self.j1_x) - LOOK_ASIDE
            self.looks += 1
            return "look", (yaw, tuple(q4[1:])), \
                f"not found whole after the look: object to the left of the jaw ({self.looks}/{self.max_looks})"
        if best is None and partials and self.looks < self.max_looks:
            # the partial one most like the wanted class; with no class asked, the nearest
            p, i, base, side = (max(partials, key=lambda t: t[0]) if self.cls
                                else min(partials, key=lambda t: j1_range(t[2], self.j1_x)[1]))
            yaw = j1_range(base, self.j1_x)[0]
            if side == "down":
                q234 = LOOK_DOWN
            elif side == "up":
                q234 = (self.q_home[1], self.q_home[2], self.q_home[3] + LOOK_UP_J4)
            else:
                q234 = tuple(self.q_home[1:])
            if abs(yaw - q4[0]) > 0.03 or np.abs(np.subtract(q234, q4[1:])).max() > 0.03:
                self.looks += 1
                self.want = base[:2]
                return "look", (yaw, q234), f"[{i}] partial ({p:.2f}, cut {side}): looking again " \
                                            f"({self.looks}/{self.max_looks})"
        if best is None:
            return "none", f"no whole {self.cls or 'object'} with probability >= {DETECT_MIN_PROB}"
        _, i, p, dp, cls, base = best
        yaw, rng = j1_range(base, self.j1_x)
        return "target", dict(index=i, cls=cls, prob=p, pose=self.pose or dp, detected_pose=dp, yaw=yaw, range=rng,
                              base=base)
