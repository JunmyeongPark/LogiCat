"""Run a trained approach policy on the real follower arm (pa01) and log each trial for comparison.

Same signals as the recordings: wrist D435 MJPEG from pa01, follower joints 1-4 (encoder, `team` offsets), 10 Hz.
Each control step sends the next action of the current chunk as the joint goal (the motor profile smooths the
0.1 s steps); a new chunk is predicted every --replan steps. Stops on convergence (learning/approach_stop.py), on
timeout, or on Enter / Ctrl-C (the arm then holds where it is).

Safety: goals are clipped to the follower joint range and to --max-step rad per 0.1 s; --dry-run predicts and logs
without moving the arm. The arm goes to the start pose first (same pose as the recordings) and waits for Enter.

    HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/robot_run.py \
        --model real=~/vla_dataset/runs/real_v1_1206_2338 --task "approach the can" --scenario can_center

After each trial it asks: s = success (fingers around the top, ready to close), f = failed, d = discard, then
writes one line to --results (CSV) and the trial (images, state, commanded action) under --log-dir in the
recording layout, so it can be viewed or replayed like any episode.
"""
from __future__ import annotations

import argparse
import csv
import select
import struct
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent), str(Path.home() / "logicat-teleop"),
                str(HERE.parents[1] / "logicat_executor"), str(HERE.parents[1] / "tools")]
from approach_stop import ApproachStop  # noqa: E402
from chunk_smooth import smooth_path  # noqa: E402
from logicat_executor import arm_ik  # noqa: E402
from logicat_teleop import leader_follower as lf  # noqa: E402
from vla_policy import VLAPolicy  # noqa: E402

BUS_RETRIES = [0]   # resends since the last reset (printed per trial)


def retry_bus_over_wifi(tries=4):
    """Over the Wi-Fi bridge a reply sometimes comes late ("no status packet"): resend the same packet.
    Every packet we send is a read or a goal/setting write, so sending it again is harmless."""
    orig = lf.Protocol2.txrx

    def txrx(self, *args, **kw):
        for k in range(tries):
            try:
                return orig(self, *args, **kw)
            except RuntimeError as e:
                if "no status packet" not in str(e) or k == tries - 1:
                    raise
                BUS_RETRIES[0] += 1
                time.sleep(0.2)

    lf.Protocol2.txrx = txrx

    # a late reply to an earlier packet (e.g. a write's empty status) can be taken as one of the sync_read replies:
    # check every motor answered with the asked length, else read again
    def sync_read(self, ids, addr, length):
        for k in range(tries):
            replies = dict(self.txrx(0xFE, 0x82, struct.pack("<HH", addr, length) + bytes(ids), replies=len(ids)))
            if all(len(replies.get(i, b"")) == length for i in ids):
                return [replies[i] for i in ids]
            BUS_RETRIES[0] += 1
            time.sleep(0.2)
        raise RuntimeError(f"sync_read: bad replies {[(i, len(replies.get(i, b''))) for i in ids]}")

    lf.Protocol2.sync_read = sync_read


def wait_ticks(arm, goal, joints, timeout=8.0, tol=40):
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        now = arm.present_ticks()
        if max(abs(int(now[j]) - int(goal[j])) for j in joints) <= tol:
            return
        time.sleep(0.05)


WRIST_STRAIGHT = 0.0   # rad, joint4 in line with the arm (URDF zero, mine offsets)


def to_rest(arm, off, limits):
    """Fold to the rest pose without snagging on the body: joints 1-3 go to rest and the wrist straightens in line
    with the arm, all at once; then the wrist turns to its rest angle."""
    rest = np.clip(np.asarray(lf.REST_POSE, float), *limits)
    folded = np.r_[rest[:3], WRIST_STRAIGHT]
    lf.move_to(arm, off, folded, limits)   # 1. all at once (torque on, slow profile)
    wait_ticks(arm, lf.q_to_ticks(np.r_[folded, 0.0], off), [0, 1, 2, 3])
    goal = lf.q_to_ticks(np.r_[rest, 0.0], off)   # 2. wrist to its rest angle
    goal[4] = arm.present_ticks()[4]
    arm.goal(goal)
    wait_ticks(arm, goal, [3])


MISSION_YAML = Path(__file__).resolve().parents[2] / "logicat_mission/config/mission.yaml"
GRIP_CURRENT = {"can": 90, "bottle": 90, "carton": 60}   # raw DYNAMIXEL goal current per class (VLA plan A1)
GRIP_OPEN = 0.0215   # m, gripper_left_joint open command (logicat_mission/config/real_executor.example.yaml grip_open)


def grip_config():
    """grip (closed, empty_margin, open_threshold) and pick.goal_current per class from mission.yaml."""
    import yaml

    def find(node, key):
        if isinstance(node, dict):
            if key in node:
                return node[key]
            for v in node.values():
                r = find(v, key)
                if r is not None:
                    return r
        return None

    cfg = yaml.safe_load(MISSION_YAML.read_text())
    # pick.goal_current left mission.yaml in main 446476f (planning-control integration); its last values
    return find(cfg, "grip"), find(cfg, "goal_current") or dict(GRIP_CURRENT)


def set_grip_current(arm, raw):
    """Gripper Goal Current (raw DYNAMIXEL units): the most current the gripper uses to close, so the grasp force."""
    import struct
    if isinstance(arm, lf.DxlMotors):
        arm.bus.write(arm.IDS[4], arm.GOAL_CURRENT, struct.pack("<h", int(raw)))
    else:
        arm.write(lf.ADDR_GOAL_CURRENT_GRIPPER, struct.pack("<h", int(raw)))
        arm.write_u8(lf.ADDR_GOAL_CURRENT_WRITE_GRIPPER, 1)


def return_to_start(arm, off, start, limits, grip_m=None, grip_raw=None):
    """Slowly back to the start pose. grip_m: keep commanding the gripper closed to grip_m (holding an object) with
    Goal Current grip_raw; None = gripper stays where it is."""
    ticks = arm.present_ticks()
    q = lf.ticks_to_q(ticks, off)
    goal = lf.q_to_ticks(np.r_[np.clip(start, *limits), q[4] if grip_m is None else grip_m], off)
    if grip_m is None:
        goal[4] = ticks[4]
    arm.profile(lf.GOTO_ACC, lf.GOTO_VEL)   # also resets the gripper current: set it again below
    if grip_raw is not None:
        set_grip_current(arm, grip_raw)
    arm.goal(goal)
    wait_ticks(arm, goal, [0, 1, 2, 3], timeout=12.0)


def push_to_range(arm, off, target_r, limits, tol=0.015, max_push=0.08, step=0.02):
    """Post-correction: the VLA tends to stop short. If the TCP is more than tol short of the detected object range
    target_r (m from the joint1 axis), move it straight forward (joint1, TCP height and tool pitch kept) up to
    max_push, in step-sized moves. Returns the push in m (0 = none)."""
    ticks = arm.present_ticks()
    q = lf.ticks_to_q(ticks, off)
    r0, z, pitch = arm_ik.fk(*q[1:4])
    goal_r = min(target_r, r0 + max_push)
    if target_r - r0 <= tol:
        print(f"  range ok: TCP {r0:.3f} m, object {target_r:.3f} m", flush=True)
        return 0.0
    n = max(1, int(np.ceil((goal_r - r0) / step)))
    plan = []
    for r in np.linspace(r0, goal_r, n + 1)[1:]:
        q234, c = arm_ik.ik(r, z, pitch)
        q4 = np.r_[q[0], q234]
        if abs(c) > 1 or np.any(q4 < limits[0]) or np.any(q4 > limits[1]):
            break
        plan.append(q4)
    if not plan:
        print(f"  push skipped: TCP {r0:.3f} m, object {target_r:.3f} m, out of reach", flush=True)
        return 0.0
    arm.profile(lf.GOTO_ACC, lf.GOTO_VEL)
    for q4 in plan:
        goal = lf.q_to_ticks(np.r_[q4, 0.0], off)
        goal[4] = ticks[4]   # gripper stays open
        arm.goal(goal)
        wait_ticks(arm, goal, [1, 2, 3], timeout=4.0)
    r1 = arm_ik.fk(*lf.ticks_to_q(arm.present_ticks(), off)[1:4])[0]
    print(f"  push: TCP {r0:.3f} -> {r1:.3f} m (object {target_r:.3f} m)", flush=True)
    return r1 - r0


def move_gripper(arm, off, m, wait=1.5):
    """Gripper to m (gripper_left_joint metres), arm joints held; returns the gripper position after `wait` s."""
    ticks = arm.present_ticks()
    goal = lf.q_to_ticks(np.r_[lf.ticks_to_q(ticks, off)[:4], m], off)
    goal[:4] = ticks[:4]
    arm.goal(goal)
    time.sleep(wait)
    return float(lf.ticks_to_q(arm.present_ticks(), off)[4])


TASKS = {"can": "approach the can", "bottle": "approach the bottle", "carton": "approach the carton"}


def enter_pressed():
    return bool(select.select([sys.stdin], [], [], 0)[0]) and sys.stdin.readline() is not None


# A wrong target is worse than a missed one (the arm turns to it and grabs at nothing): only whole objects with a
# clear class. Partial ones (cut by the image edge or the gripper mask) get a short length and a crop of a fragment,
# e.g. a lying PET bottle half under the closed jaw read as "carton 0.56, 79 mm long" (2026-12-10).
DETECT_MIN_PROB = 0.6
# A partial object is still a target when the class is clear and the fitted size fits it: a standing can in front,
# half behind the closed jaw, read "can 0.98, d44 x 133 mm" and a second look (camera down) put it in the jaw's depth
# shadow, where it was not found at all (2026-12-10). The half-hidden PET bottle read "carton 0.56, 79 mm": still out.
PARTIAL_OK_PROB = 0.9
# fitted size per class (mm): long side min..max, short side max, middle side max. From the 2026-12-10 detections
# (prob >= 0.6): can 105-133 x 44-59 x 21-50, bottle 138-178 x 44-60 x 44-60, carton 74-128 x 36-56 x 24-53, plus
# margin. Rejects scraps at the jaw edge (a "carton" 47-50 mm long) and the arena's wall boxes: 205 x 205 x 70 mm
# standing on a 205 x 70 face (up to 5; docs/mission-flow.md) fit as 70 / 205 / 205, which the long and short sides
# alone would let through as a bottle; the middle side (a bottle's diameter, at most 60 seen) does not, also when
# the 70 mm thick box is fit as a cylinder (d70).
CLASS_SIZE = {"can": (95, 150, 70, 75), "bottle": (120, 260, 68, 68), "carton": (70, 160, 65, 80)}


def fitted_dims(shape):
    """Sorted (short, mid, long) mm from the floor_objects shape text, None if not parsable."""
    import re
    c = re.search(r"cylinder \w+ d(\d+) L(\d+)", shape)
    if c:
        return sorted([int(c.group(1))] * 2 + [int(c.group(2))])
    b = re.search(r"box (\d+)x(\d+)x(\d+)", shape)
    return sorted(map(int, b.groups())) if b else None


SCAN_X = -0.030        # base_scan in base_link (URDF scan_joint; beam 142.5 mm above the floor)
WALL_LEN = 0.12        # m: a LiDAR cluster longer than this at the object is a wall box (205 x 70), not a bottle (~0.06)


def lidar_reject(scan, xy, near=0.10, gap=0.04):
    """Why the LiDAR says the object at base_link `xy` is a wall (None = fine). Objects below the beam (cans, cartons,
    anything lying) give no points there; a standing bottle gives a ~6 cm blob; a wall box a >= 7 cm x 20 cm line."""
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
    while frontier:   # grow along neighbouring points (gaps under `gap`)
        i = frontier.pop()
        for j in np.flatnonzero(np.linalg.norm(pts - pts[i], axis=1) < gap):
            if int(j) not in cluster:
                cluster.add(int(j))
                frontier.append(int(j))
    c = pts[sorted(cluster)]
    length = float(np.max(np.linalg.norm(c[:, None] - c[None], axis=2)))
    return f"LiDAR line {length * 100:.0f} cm long there (wall box)" if length > WALL_LEN else None


def size_reject(cls, shape):
    """Why this fitted shape cannot be a `cls` (None = plausible)."""
    d = fitted_dims(shape)
    if d is None:
        return "no size"
    lo, hi, short_max, mid_max = CLASS_SIZE[cls]
    if not lo <= d[2] <= hi:
        return f"long side {d[2]} mm outside {lo}-{hi}"
    if d[0] > short_max:
        return f"short side {d[0]} mm over {short_max}"
    if d[1] > mid_max:
        return f"middle side {d[1]} mm over {mid_max}"
    return None


def detected_pose(shape):
    """standing / lying from the floor_objects shape text, None for an unknown shape."""
    import re
    if shape.startswith("cylinder"):
        return "lying" if "lying" in shape else "standing"
    m = re.search(r"box \d+x\d+x(\d+)", shape)
    return None if m is None else ("standing" if int(m.group(1)) >= 90 else "lying")


# Second looks for a partial object (joints 2-4; joint1 stays): the jaw is fixed in the image, so moving the camera
# moves the object out of it. The observation pose sits at the joint limits (j3 -1.08, j4 2.04), so "look down"
# folds joints 2-3 instead of tilting the wrist. The lower half of the image is the jaw or its stereo-depth shadow
# (no depth even on an object there): camera 54 -> 74 deg down puts the floor 0.16-0.20 m ahead at v 164-217, above it
# (grid search; a can just ahead, depthless at 64 deg, was found whole, 2026-12-10). The robot's own plates come into
# view then: see ROBOT_FRONT.
LOOK_DOWN = (-0.42, -0.80, 2.02)
ROBOT_FRONT, ROBOT_HALF_W = 0.07, 0.18   # base_link: centred inside = the robot's own plates (seen at x 0.04-0.06;
                                         # a bottle standing against the bumper was at 0.08)
LOOK_UP_J4 = -0.25        # wrist up from the observation pose: objects cut at the top edge come down into the image
LOOK_ASIDE = 0.25         # rad past the object (joint1 to its right): it shows left of the jaw, ~145 px off centre
# Nothing of the chosen class in sight: the closed jaw hides the floor just ahead and to the right (where an object in
# front usually is). Turning joint1 right brings that floor out left of the jaw; then the same, camera down.
SCAN = ((-0.30, None), (-0.30, LOOK_DOWN))
LOOK_MAX_RANGE = 0.42     # m from the joint1 axis: a second look only for objects the arm could pick (the dataset
                          # ends at 0.31 +- 0.06 m); a far one cut at the top edge was a wall box (2026-12-10)


def look_for(o, shape_hw=(480, 640)):
    """Which second look frees a partial object: 'side' (left/right edge -> turn joint1), 'up' (top edge) or 'down'
    (bottom edge or the gripper mask)."""
    x1, y1, x2, y2 = o["bbox"]
    h, w = shape_hw
    if x1 <= 0 or x2 >= w:
        return "side"
    if y1 <= 0:
        return "up"
    return "down"


def detect_target(fc, rx, cp, q4, save_dir, k, scan=None, look=None, max_looks=2):
    """Detection at the current pose + class/pose menu. Returns (task, cls, pose, yaw, range) or None (quit).
    Highest probability of the chosen class (>= DETECT_MIN_PROB) among whole objects, the chosen pose first.
    No whole match but a partial object (cut by the image edge or the gripper mask): look(yaw, q234) moves the camera
    (joint1 to it for a side cut, LOOK_DOWN / wrist up for a bottom / top cut) and returns the new joints, then detect
    again with the same choice (at most max_looks times). The final yaw / range use the joints of that detection."""
    import math
    choice, looks, q_home = None, 0, np.array(q4, float)   # q_home: the detection pose to come back to
    want = None   # base_link xy of the partial object we are looking for
    scanned = 0   # SCAN steps done for this choice
    while True:
        rx.depths.clear()        # every detection (also "r" after moving things) on 5 new depth frames, none from before
        t_w = time.monotonic()   # Wi-Fi can be slow to refill it
        while len(rx.depths) < rx.depths.maxlen and time.monotonic() - t_w < 15:
            time.sleep(0.05)
        if not rx.depths:
            print("no depth frames for 15 s (Wi-Fi / camera on pa01): back to the menu", flush=True)
            choice, looks = None, 0
            if ask("Enter = detect again, q = quit: ", {"", "q"}) == "q":
                return None
            continue
        color, depth, K = rx.latest_stable()
        res = fc.detect(color, depth, K, rx.mask)
        lines = fc.report(res, color, save_dir, k[0], echo=False)
        k[0] += 1
        with open(save_dir / "log.txt", "a") as f:
            f.write(f"# joint1 {q4[0]:+.3f}\n" + "\n".join(lines) + "\n")
        print(lines[0], flush=True)
        for i, o in enumerate(res["objs"]):
            c = int(res["probs"][i].argmax())
            print(f"  [{i}] {fc.classes[c]} {res['probs'][i][c]:.2f}{' partial' if o['touches_edge'] else ''}  "
                  f"{o['shape']}  xyz {o['xyz']}", flush=True)
        if choice is None:
            c = ask("class  1 = can, 2 = bottle, 3 = carton  (r = detect again, q = quit): ", {"1", "2", "3", "r", "q"})
            if c == "q":
                return None
            if c == "r":
                continue
            choice = (("can", "bottle", "carton")[int(c) - 1],
                      ("standing", "lying")[int(ask("pose   1 = standing, 2 = lying: ", {"1", "2"})) - 1])
        cls, pose = choice
        best, partials = None, []
        for i, o in enumerate(res["objs"]):
            p = float(res["probs"][i][fc.classes.index(cls)])
            base = cp.to_base(list(q4), [o["xyz"]])[0]
            if base[0] < ROBOT_FRONT and abs(base[1]) < ROBOT_HALF_W:
                print(f"  [{i}] skipped: the robot's own body (base x {base[0]:.2f} m)", flush=True)
                continue
            wall = lidar_reject(scan() if scan else None, base)
            dp = detected_pose(o["shape"])
            if o["touches_edge"] and not (p >= PARTIAL_OK_PROB and dp is not None and not size_reject(cls, o["shape"])):
                if not wall and math.hypot(base[0] - arm_ik.J1_X, base[1]) <= LOOK_MAX_RANGE:
                    partials.append((p, i, base, look_for(o)))
                print(f"  [{i}] skipped: partial (cut by the image edge or the gripper mask)", flush=True)
                continue
            if dp is None or p < DETECT_MIN_PROB:
                continue
            why = size_reject(cls, o["shape"]) or wall
            if why:
                print(f"  [{i}] skipped: not a {cls} ({why})", flush=True)
                continue
            score = p + (1.0 if dp == pose else 0.0)
            if best is None or score > best[0]:
                best = (score, i, p, dp, o, base)
        if best is None and want is None and not partials and look is not None and scanned < len(SCAN):
            dj1, q234 = SCAN[scanned]
            scanned += 1
            q234 = tuple(q_home[1:]) if q234 is None else q234
            print(f"  no {cls} in sight (behind the jaw?): joint1 {q_home[0] + dj1:+.3f}, joints 2-4 "
                  f"{np.round(q234, 2).tolist()}, scanning ({scanned}/{len(SCAN)})", flush=True)
            q4 = look(float(q_home[0] + dj1), q234)
            continue
        if best is None and want is not None and look is not None and looks < max_looks:
            # still partial, or gone (behind the jaw / in its depth shadow): turn joint1 past it so it shows left of
            # the jaw, keeping the camera tilt it was seen with (from the detection pose it would be behind the jaw)
            yaw = math.atan2(want[1], want[0] - arm_ik.J1_X) - LOOK_ASIDE
            looks += 1
            print(f"  not found whole after the look: joint1 {yaw:+.3f} (object to the left of the jaw), "
                  f"looking again ({looks}/{max_looks})", flush=True)
            q4 = look(yaw, tuple(q4[1:]))
            continue
        if best is None and partials and look is not None and looks < max_looks:
            p, i, base, side = max(partials, key=lambda t: t[0])   # the partial one most like the chosen class
            yaw = math.atan2(base[1], base[0] - arm_ik.J1_X)
            # always turn joint1 to it; a top / bottom cut also tilts the camera (from the detection pose, so
            # repeated looks do not add up)
            if side == "down":
                q234 = LOOK_DOWN
            elif side == "up":
                q234 = (q_home[1], q_home[2], q_home[3] + LOOK_UP_J4)
            else:
                q234 = tuple(q_home[1:])
            if abs(yaw - q4[0]) > 0.03 or np.abs(np.subtract(q234, q4[1:])).max() > 0.03:
                looks += 1
                want = base[:2]
                print(f"  [{i}] partial ({cls} {p:.2f}, cut {side}): joint1 {yaw:+.3f}, joints 2-4 "
                      f"{np.round(q234, 2).tolist()}, looking again ({looks}/{max_looks})", flush=True)
                q4 = look(yaw, q234)
                continue
        if best is None:
            print(f"no whole {cls} with probability >= {DETECT_MIN_PROB}: detecting again", flush=True)
            if (looks or scanned) and look is not None:   # back to the detection pose (looks do not add up)
                q4 = look(float(q_home[0]), tuple(q_home[1:]))
            choice, looks, want, scanned = None, 0, None, 0
            continue
        _, i, p, dp, o, b = best
        yaw, rng = math.atan2(b[1], b[0] - arm_ik.J1_X), math.hypot(b[0] - arm_ik.J1_X, b[1])
        task = f"pick up the {pose} {cls}"
        print(f">>> target [{i}] {cls} {p:.2f} (detected {dp}), joint1 {yaw:.3f} rad, range {rng:.3f} m "
              f"-> \"{task}\"", flush=True)
        return task, cls, pose, yaw, rng


def ask(prompt, choices, eof="q"):
    while True:
        try:
            c = input(prompt).strip().lower()
        except EOFError:
            return eof
        if c in choices:
            return c


class Prefetch:
    """Predicts the next chunk in a thread so the 10 Hz loop never waits for the ~0.3 s inference."""

    def __init__(self, pol, task, offset=0.0):
        self.pol, self.task, self.offset = pol, task, offset   # offset: added to the predicted chunk (--j1-relative)
        self.thread, self.result = None, None

    def start(self, rgb, q, step):
        self.result = None
        self.thread = threading.Thread(target=self._run, args=(rgb.copy(), q.copy(), step), daemon=True)
        self.thread.start()

    def _run(self, rgb, q, step):
        self.result = (self.pol.chunk(rgb, q, self.task) + self.offset, step, self.pol.last_ms)

    def busy(self):
        return self.thread is not None and self.thread.is_alive()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True, help="name=path of the training run (or checkpoint)")
    ap.add_argument("--task", default="", help='e.g. "approach the can" (or can / bottle / carton)')
    ap.add_argument("--scenario", default="", help="free label for the results table, e.g. can_center")
    ap.add_argument("--trials", type=int, default=100, help="stop after this many trials")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--robot", default="mine", choices=sorted(lf.ROBOT_OFFSETS))
    ap.add_argument("--camera-url", default="http://10.2.150.66:8080/stream")
    ap.add_argument("--hz", type=float, default=10.0, help="action rate; the policy was trained at 10")
    ap.add_argument("--replan", type=int, default=10, help="steps of a chunk executed before predicting again")
    ap.add_argument("--smooth", default="ensemble", choices=["ensemble", "spline", "blend"],
                    help="ensemble: weighted mean of every chunk's action for this step (ACT temporal ensembling); "
                         "spline: smooth path per chunk with a hard end point (chunk_smooth.py); "
                         "blend: follow the chunk, cross-fade on a new one")
    ap.add_argument("--ens-k", type=float, default=0.1,
                    help="ensemble weight exp(-k * steps since the chunk was predicted): larger = newer chunks count more")
    ap.add_argument("--lam", type=float, default=2.0, help="spline smoothness (larger = smoother, looser fit)")
    ap.add_argument("--blend",type=int, default=5, help="steps to cross-fade from the old chunk to a new one")
    ap.add_argument("--interp", type=int, default=1,
                    help="send each step's goal in this many evenly spaced pieces within the step (5 at 10 Hz = a "
                         "goal every 20 ms, like the 50 Hz leader-follower recording): the arm keeps moving instead "
                         "of reaching each 0.1 s goal early and stopping. 1 = one goal per step")
    ap.add_argument("--read-every", type=int, default=1,
                    help="read the joints every N steps (and whenever the next chunk is asked for); 1 = every step")
    ap.add_argument("--max-step",type=float, default=0.12, help="largest joint change per step [rad]")
    ap.add_argument("--max-steps", type=int, default=150, help="timeout in steps (15 s)")
    ap.add_argument("--acc", type=int, default=20)
    ap.add_argument("--vel", type=int, default=150)
    ap.add_argument("--start-pose", type=float, nargs=4, default=lf.START_POSE)
    ap.add_argument("--dry-run", action="store_true", help="never send goals; predict and log only")
    ap.add_argument("--return-after-grip", action="store_true",
                    help="after the approach (and --grip) go back to the start pose, still holding; the gripper opens "
                         "once the result (s/f/d) is entered")
    ap.add_argument("--no-rest", action="store_true",
                    help="go straight to the start pose (no rest pose first), e.g. right after detection in that pose")
    ap.add_argument("--hold-j1", action="store_true",
                    help="ignore the policy's joint1: joint1 stays where the trial started, only joints 2-4 follow")
    ap.add_argument("--j1-relative", action="store_true",
                    help="give the policy joint1 relative to the trial start (0 at the start) and shift its joint1 back: "
                         "the dataset's joint1 is within +-0.17 rad (objects always in front), so after turning joint1 "
                         "to an object on the side the raw value (-0.5) is out of range and the arm stops halfway down")
    ap.add_argument("--target-range", type=float, default=None,
                    help="detected object distance from the joint1 axis (m): after the VLA stops, push the TCP "
                         "straight forward to it if it is more than 1.5 cm short (at most 8 cm), then grip")
    ap.add_argument("--settle-window", type=int, default=8, help="with --target-range: steps (0.8 s) the TCP must stay still")
    ap.add_argument("--settle-tcp", type=float, default=0.01, help="with --target-range: TCP spread allowed (m)")
    ap.add_argument("--settle-near", type=float, default=0.03,
                    help="with --target-range: settled only when the TCP is at most this short of the object (m)")
    ap.add_argument("--grip-closed", type=float, default=-0.010,
                    help="gripper close command (m). Motors are driven directly here, so it can go past the "
                         "ros2_control lower limit mission.yaml grip.closed uses (-0.003, pads still 18.6 mm apart)")
    ap.add_argument("--grip", action="store_true",
                    help="after convergence close the gripper under current control (pick.goal_current per class in "
                         "mission.yaml) and report holding / empty (grip.closed + empty_margin); opens it at the start")
    ap.add_argument("--detect", action="store_true",
                    help="each trial: --start-pose with joint1 0 -> floor detection + class/pose menu (classified by the "
                         "VLA's own VLM, weights shared) -> joint1 to the object -> VLA. Sets the task, joint1 and "
                         "--target-range per trial; implies --hold-j1. --scenario is a prefix (+ _pose_class)")
    ap.add_argument("--detect-grip", type=float, default=-0.010,
                    help="with --detect: gripper (m) while detecting. Closed: the open jaw hides the middle of the "
                         "image, right where an object in front lies; tools/wrist_jaw_mask.png is the closed jaw. "
                         "It opens together with the joint1 turn to the object (the dataset starts open)")
    ap.add_argument("--detect-dir", type=Path, default=HERE / "runs" / "integ",
                    help="with --detect: detection logs and scene images (one folder per run)")
    ap.add_argument("--results", type=Path, default=Path.home() / "vla_dataset/experiments/results.csv")
    ap.add_argument("--log-dir", type=Path, default=Path.home() / "vla_dataset/experiments/trials")
    a = ap.parse_args()
    task = TASKS.get(a.task, a.task)
    if not a.detect and not task:
        sys.exit("--task is required (or --detect)")
    if a.detect:
        a.hold_j1 = True
    grip_current = None
    if a.grip:
        grip_cfg, currents = grip_config()
        grip_cfg["closed"] = a.grip_closed

        def grip_for(task):
            cls = next((c for c in ("can", "bottle", "carton") if c in task), None)
            if cls is None or cls not in currents:
                sys.exit(f"--grip: no pick.goal_current class in the task '{task}'")
            cur = int(currents[cls])
            print(f"grip: {cls}, goal current {cur} raw, closed {grip_cfg['closed']} m, "
                  f"empty below {grip_cfg['closed'] + grip_cfg['empty_margin']:.4f} m", flush=True)
            return cur
        if task:
            grip_current = grip_for(task)
    name, path = a.model.split("=", 1)

    print(f"loading {name} ...", flush=True)
    pol = VLAPolicy(path)
    cam = lf.CameraMjpeg(a.camera_url)
    if "://" in a.port:
        retry_bus_over_wifi()
    arm = lf.connect(a.port, "auto")
    sock = getattr(getattr(getattr(arm, "bus", None), "s", None), "_socket", None)
    if sock is not None:   # socket:// bridge: without this, a read request waits behind the unacked goal writes (Nagle)
        import socket
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        print("bus: TCP_NODELAY on", flush=True)
    off = lf.ROBOT_OFFSETS[a.robot]
    lo, hi = lf.ROBOT_LIMITS[a.robot]
    writers = {}

    def writer_for(scenario, task):
        if (scenario, task) not in writers:
            writers[(scenario, task)] = lf.EpisodeWriter(
                a.log_dir / f"{name}__{scenario or 'na'}", task, a.hz,
                dict(model=name, model_dir=str(pol.dir), scenario=scenario, follower_robot=a.robot))
        return writers[(scenario, task)]
    scenario, target_range, trial_start = a.scenario, a.target_range, np.asarray(a.start_pose)
    writer = writer_for(scenario, task) if task else None
    if a.detect:
        import rclpy
        from camera_pose import CameraPose, set_robot
        from floor_classify import FloorClassifier
        from wrist_deproject import Receiver

        from rclpy.executors import SingleThreadedExecutor

        fc = FloorClassifier(pol.policy, pol.image_key)   # same VLM as the VLA: nothing extra loaded but the back half
        rclpy.init()
        set_robot(a.robot)
        cp = CameraPose()
        det_dir = a.detect_dir / datetime.now().strftime("%m%d_%H%M%S")
        det_dir.mkdir(parents=True, exist_ok=True)
        det_k = [0]

        class DetectCam:
            """Depth + color subscription only while detecting: kept open during the VLA run, the images crossed
            Wi-Fi and were decoded in this process, and the 10 Hz control steps stretched to ~280 ms."""

            def __enter__(self):
                self.node = rclpy.create_node("robot_run_detect")
                self.rx = Receiver(self.node)
                from rclpy.qos import qos_profile_sensor_data
                from sensor_msgs.msg import LaserScan
                self.scan = None

                def on_scan(m):
                    self.scan = m
                self.node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
                self.ex = SingleThreadedExecutor()
                self.ex.add_node(self.node)
                threading.Thread(target=self.ex.spin, daemon=True).start()
                t_wait = time.monotonic()
                while self.rx.latest()[2] is None or len(self.rx.depths) < self.rx.depths.maxlen:
                    if time.monotonic() - t_wait > 20:
                        sys.exit("no depth/color frames for detection (check the camera on pa01 and WRIST_NS)")
                    time.sleep(0.05)
                return self.rx

            def __exit__(self, *exc):
                self.ex.shutdown(timeout_sec=1.0)
                self.node.destroy_node()
        print(f"detection logs {det_dir}", flush=True)
    a.results.parent.mkdir(parents=True, exist_ok=True)
    new_file = not a.results.exists()
    period = 1.0 / a.hz
    t_wait = time.monotonic()
    while not cam.fresh(0.5):
        if time.monotonic() - t_wait > 10:
            sys.exit("no camera frames (check the MJPEG server on pa01)")
        time.sleep(0.1)

    try:
        for trial in range(a.trials):
            if not a.dry_run:
                # like armdash: b (rest, folded) first, then x (start pose, joints 1-3 first, wrist last)
                if not a.no_rest:
                    print(f"\n[{name}] trial {trial + 1}: rest pose ...", flush=True)
                    to_rest(arm, off, (lo, hi))
                if a.detect:
                    det_pose = np.r_[0.0, np.asarray(a.start_pose)[1:]]
                    print(f"\n[{name}] trial {trial + 1}: detection pose ...", flush=True)
                    q_now = lf.ticks_to_q(arm.present_ticks(), off)
                    if np.abs(q_now[:4] - det_pose).max() > 0.03:
                        lf.move_to(arm, off, det_pose, (lo, hi), wrist_last=True)
                        time.sleep(2.5)
                    print(f"  gripper closed for detection: {move_gripper(arm, off, a.detect_grip):.4f} m", flush=True)
                    time.sleep(0.5)   # a fresh, still frame
                    dc = DetectCam()

                    def look(yaw, q234):
                        """joints to (yaw, q234) (gripper stays closed), wait for fresh still frames; joints 1-4."""
                        g = lf.q_to_ticks(np.r_[np.clip(np.r_[yaw, q234], lo, hi), a.detect_grip], off)
                        arm.profile(lf.GOTO_ACC, lf.GOTO_VEL)
                        arm.goal(g)
                        wait_ticks(arm, g, [0, 1, 2, 3], timeout=6.0)
                        time.sleep(0.5)
                        dc.rx.depths.clear()
                        return lf.ticks_to_q(arm.present_ticks(), off)[:4]   # detect_target waits for frames
                    with dc as rx:
                        pick = detect_target(fc, rx, cp, lf.ticks_to_q(arm.present_ticks(), off)[:4], det_dir, det_k,
                                             scan=lambda: dc.scan, look=look)
                    if pick is None:
                        break
                    task, pcls, ppose, yaw, target_range = pick
                    scenario = f"{a.scenario}_{ppose}_{pcls}" if a.scenario else f"{ppose}_{pcls}"
                    writer = writer_for(scenario, task)
                    if a.grip:
                        grip_current = grip_for(task)
                    trial_start = np.r_[yaw, np.asarray(a.start_pose)[1:]]
                if a.detect:
                    # joint1 to the object and the gripper open in one goal (joints 2-4 already at the start pose)
                    print(f"[{name}] trial {trial + 1}: joint1 {trial_start[0]:+.3f} rad + gripper open ...", flush=True)
                    goal = lf.q_to_ticks(np.r_[np.clip(trial_start, lo, hi), GRIP_OPEN], off)
                    arm.profile(lf.GOTO_ACC, lf.GOTO_VEL)
                    arm.goal(goal)
                    wait_ticks(arm, goal, [0, 1, 2, 3, 4], timeout=8.0)
                    time.sleep(0.5)
                    print(f"  at joint1 {lf.ticks_to_q(arm.present_ticks(), off)[0]:+.3f} rad, gripper "
                          f"{lf.ticks_to_q(arm.present_ticks(), off)[4]:.4f} m", flush=True)
                else:
                    print(f"[{name}] trial {trial + 1}: start pose ...", flush=True)
                    lf.move_to(arm, off, trial_start, (lo, hi), wrist_last=True)
                    time.sleep(2.5)
                    if a.grip:
                        print(f"  gripper open: {move_gripper(arm, off, GRIP_OPEN):.4f} m", flush=True)
            # --detect: the object was just found and chosen, run straight away (Enter during the run still stops it)
            c = "" if a.detect else ask("place the object, Enter = run, q = quit: ", {"", "q"})
            if c == "q":
                if not a.dry_run:
                    print("quit: folding to the rest pose ...", flush=True)
                    to_rest(arm, off, (lo, hi))
                break
            q = lf.ticks_to_q(arm.present_ticks(), off)
            if not a.dry_run:
                arm.profile(a.acc, a.vel)
            stop = ApproachStop(q[:4], max_steps=a.max_steps)
            tcp_recent = []   # commanded TCP (r, z) of the last steps, for the "settled near the object" stop
            writer.start()
            goal4, reason, lat = q[:4].copy(), None, []
            j1_hold = float(q[0])   # --hold-j1: joint1 stays here
            j1_off = np.array([j1_hold if a.j1_relative else 0.0, 0.0, 0.0, 0.0])   # policy frame = robot - j1_off
            pre = Prefetch(pol, task, j1_off)
            bgr = cam.bgr
            chunk, c0 = pol.chunk(bgr[:, :, ::-1], q[:4] - j1_off, task) + j1_off, 0  # first chunk: wait for it
            lat.append(pol.last_ms)
            step, old, o0, switch, path, goal_prev = 0, None, 0, 0, None, goal4.copy()
            chunks = [(0, chunk)]   # ensemble: every chunk still covering the coming steps, with its start step
            t_next = time.monotonic()
            t_read, t_send, t_log = [], [], []   # per-step time breakdown (s)
            BUS_RETRIES[0] = 0
            print("running (Enter = stop)", flush=True)
            while reason is None:
                now = time.monotonic()
                if now < t_next:
                    time.sleep(t_next - now)
                t_next += period
                if enter_pressed():
                    reason = "operator"
                    break
                # over Wi-Fi a read takes 40-100 ms and pushed the 20 ms goal pieces into one burst: read only when
                # the next chunk is asked for, and every --read-every steps for the log; else the last read
                wants_chunk = not pre.busy() and pre.result is None and step - c0 >= max(1, a.replan - 4)
                if step == 0 or wants_chunk or step % max(1, a.read_every) == 0:
                    t0 = time.monotonic()
                    ticks = arm.present_ticks()
                    t_read.append(time.monotonic() - t0)
                    q = lf.ticks_to_q(ticks, off)
                bgr, cam_t = cam.bgr, cam.t
                # ask for the next chunk a few steps before the current one has run --replan steps;
                # it is used from the step it was asked at (actions it would have taken meanwhile are skipped)
                if wants_chunk:
                    pre.start(bgr[:, :, ::-1], q[:4] - j1_off, step)
                if pre.result is not None and step - c0 >= a.replan:
                    old, o0 = chunk, c0
                    chunk, c0, ms = pre.result
                    pre.result = None
                    lat.append(ms)
                    switch = step
                    path = None
                    chunks.append((c0, chunk))
                k = min(step - c0, len(chunk) - 1)
                act = chunk[k]
                if a.smooth == "ensemble" and any(step - s0 < len(ch) for s0, ch in chunks):
                    chunks = [(s0, ch) for s0, ch in chunks if step - s0 < len(ch)]
                    w = np.array([np.exp(-a.ens_k * (step - s0)) for s0, _ in chunks])
                    act = (w[:, None] * np.stack([ch[step - s0] for s0, ch in chunks])).sum(0) / w.sum()
                elif a.smooth == "spline":
                    # one smooth path per chunk: continues the goals already sent, ends exactly on the chunk's end
                    if path is None:
                        path = smooth_path(goal_prev, goal4, chunk[k:], a.lam)
                    act = path[min(step - switch, len(path) - 1)]
                # blend: the new chunk starts from the (lagging) measured pose, so it can jump back against the
                # old one; cross-fade from the old chunk to the new one over --blend steps
                elif old is not None and step - switch < a.blend:
                    w = (step - switch + 1) / (a.blend + 1)
                    act = (1 - w) * old[min(step - o0, len(old) - 1)] + w * act
                if a.hold_j1:
                    act = np.r_[j1_hold, act[1:]]
                target = np.clip(act, goal4 - a.max_step, goal4 + a.max_step)
                goal_prev, goal4 = goal4, np.clip(target, lo, hi)
                step += 1
                t0 = time.monotonic()
                if not a.dry_run:
                    n_sub = max(1, a.interp)
                    t_sub = t_next - period      # this step's planned start: a late bus read does not stretch it
                    for j in range(1, n_sub + 1):   # goal_prev -> goal4 in n_sub pieces across this step
                        if j > 1:
                            time.sleep(max(0.0, t_sub + (j - 1) * period / n_sub - time.monotonic()))
                        g = lf.q_to_ticks(np.concatenate([goal_prev + (goal4 - goal_prev) * j / n_sub, [0.0]]), off)
                        g[4] = ticks[4]  # gripper untouched
                        arm.goal(g)
                t_send.append(time.monotonic() - t0)
                t0 = time.monotonic()
                writer.add(bgr, q[:4], goal4, time.monotonic(), cam_t)
                t_log.append(time.monotonic() - t0)
                reason = stop.update(goal4)
                if reason is None and target_range:
                    # the joints keep jittering long after the TCP has stopped: stop once the commanded TCP has
                    # stayed within --settle-tcp for --settle-window steps, close to the detected object range
                    # (the push then covers the rest)
                    tcp_recent = (tcp_recent + [arm_ik.fk(*goal4[1:4])[:2]])[-a.settle_window:]
                    if (len(tcp_recent) == a.settle_window
                            and np.ptp(np.array(tcp_recent), axis=0).max() < a.settle_tcp
                            and target_range - tcp_recent[-1][0] < a.settle_near):
                        reason = "settled"
            steps = stop.steps
            print(f"stopped: {reason} after {steps} steps ({steps / a.hz:.1f} s), "
                  f"chunk latency median {np.median(lat):.0f} ms", flush=True)
            if t_read:
                ms = lambda v: f"{np.median(v) * 1000:.0f}/{np.max(v) * 1000:.0f}"
                print(f"  step time ms (median/max): bus read {ms(t_read)}, goal send {ms(t_send)}, log {ms(t_log)}; "
                      f"bus resends {BUS_RETRIES[0]}", flush=True)
            # a timeout still ends near the object: try the grip too (only an operator stop skips it)
            try_grip = a.grip and reason != "operator"
            if target_range and reason != "operator" and not a.dry_run:
                push_to_range(arm, off, target_range, (lo, hi))
            if try_grip and not a.dry_run:
                set_grip_current(arm, grip_current)
                pos = move_gripper(arm, off, grip_cfg["closed"])
                holding = pos > grip_cfg["closed"] + grip_cfg["empty_margin"]
                print(f"  grip ({grip_current} raw): gripper {pos:.4f} m -> {'HOLDING' if holding else 'EMPTY'}",
                      flush=True)
            if a.return_after_grip and not a.dry_run:
                gripped = try_grip
                print("back to the start pose" + (" (holding)" if gripped else "") + " ...", flush=True)
                return_to_start(arm, off, trial_start, (lo, hi),
                                grip_cfg["closed"] if gripped else None, grip_current if gripped else None)
            r = ask("result  s = success, f = failed, d = discard: ", {"s", "f", "d"})
            if a.return_after_grip and not a.dry_run:
                print(f"  gripper open: {move_gripper(arm, off, GRIP_OPEN):.4f} m", flush=True)
            if r == "d":
                writer.start()
                continue
            note = input("note (optional): ").strip()
            ep, kept = writer.save(r == "s")
            with open(a.results, "a", newline="") as f:
                w = csv.writer(f)
                if new_file:
                    w.writerow(["time", "model", "scenario", "task", "success", "stop", "steps", "latency_ms",
                                "dry_run", "episode", "note", "model_dir"])
                    new_file = False
                w.writerow([datetime.now().isoformat(timespec="seconds"), name, scenario, task, int(r == "s"),
                            reason, steps, round(float(np.median(lat)), 1), int(a.dry_run), str(ep), note, pol.dir])
            print(f"logged -> {a.results}", flush=True)
    except KeyboardInterrupt:
        print("\ninterrupted: arm holds its pose", flush=True)
    finally:
        if not a.dry_run:
            arm.goal(arm.present_ticks())  # hold where it is (torque stays on)
        cam.stop()


if __name__ == "__main__":
    main()
