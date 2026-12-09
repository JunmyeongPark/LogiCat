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
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent), str(Path.home() / "logicat-teleop")]
from approach_stop import ApproachStop  # noqa: E402
from chunk_smooth import smooth_path  # noqa: E402
from logicat_teleop import leader_follower as lf  # noqa: E402
from vla_policy import VLAPolicy  # noqa: E402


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


TASKS = {"can": "approach the can", "bottle": "approach the bottle", "carton": "approach the carton"}


def enter_pressed():
    return bool(select.select([sys.stdin], [], [], 0)[0]) and sys.stdin.readline() is not None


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

    def __init__(self, pol, task):
        self.pol, self.task = pol, task
        self.thread, self.result = None, None

    def start(self, rgb, q, step):
        self.result = None
        self.thread = threading.Thread(target=self._run, args=(rgb.copy(), q.copy(), step), daemon=True)
        self.thread.start()

    def _run(self, rgb, q, step):
        self.result = (self.pol.chunk(rgb, q, self.task), step, self.pol.last_ms)

    def busy(self):
        return self.thread is not None and self.thread.is_alive()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", required=True, help="name=path of the training run (or checkpoint)")
    ap.add_argument("--task", required=True, help='e.g. "approach the can" (or can / bottle / carton)')
    ap.add_argument("--scenario", default="", help="free label for the results table, e.g. can_center")
    ap.add_argument("--trials", type=int, default=100, help="stop after this many trials")
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--robot", default="mine", choices=sorted(lf.ROBOT_OFFSETS))
    ap.add_argument("--camera-url", default="http://10.2.150.66:8080/stream")
    ap.add_argument("--hz", type=float, default=10.0, help="action rate; the policy was trained at 10")
    ap.add_argument("--replan", type=int, default=10, help="steps of a chunk executed before predicting again")
    ap.add_argument("--smooth", default="spline", choices=["spline", "blend"],
                    help="spline: smooth path per chunk with a hard end point (chunk_smooth.py); "
                         "blend: follow the chunk, cross-fade on a new one")
    ap.add_argument("--lam", type=float, default=2.0, help="spline smoothness (larger = smoother, looser fit)")
    ap.add_argument("--blend",type=int, default=5, help="steps to cross-fade from the old chunk to a new one")
    ap.add_argument("--max-step",type=float, default=0.12, help="largest joint change per step [rad]")
    ap.add_argument("--max-steps", type=int, default=150, help="timeout in steps (15 s)")
    ap.add_argument("--acc", type=int, default=20)
    ap.add_argument("--vel", type=int, default=150)
    ap.add_argument("--start-pose", type=float, nargs=4, default=lf.START_POSE)
    ap.add_argument("--dry-run", action="store_true", help="never send goals; predict and log only")
    ap.add_argument("--results", type=Path, default=Path.home() / "vla_dataset/experiments/results.csv")
    ap.add_argument("--log-dir", type=Path, default=Path.home() / "vla_dataset/experiments/trials")
    a = ap.parse_args()
    task = TASKS.get(a.task, a.task)
    name, path = a.model.split("=", 1)

    print(f"loading {name} ...", flush=True)
    pol = VLAPolicy(path)
    cam = lf.CameraMjpeg(a.camera_url)
    arm = lf.connect(a.port, "auto")
    off = lf.ROBOT_OFFSETS[a.robot]
    lo, hi = lf.ROBOT_LIMITS[a.robot]
    writer = lf.EpisodeWriter(a.log_dir / f"{name}__{a.scenario or 'na'}", task, a.hz,
                              dict(model=name, model_dir=str(pol.dir), scenario=a.scenario, follower_robot=a.robot))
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
                print(f"\n[{name}] trial {trial + 1}: rest pose ...", flush=True)
                to_rest(arm, off, (lo, hi))
                print(f"[{name}] trial {trial + 1}: start pose ...", flush=True)
                lf.move_to(arm, off, np.asarray(a.start_pose), (lo, hi), wrist_last=True)
                time.sleep(2.5)
            c = ask("place the object, Enter = run, q = quit: ", {"", "q"})
            if c == "q":
                if not a.dry_run:
                    print("quit: folding to the rest pose ...", flush=True)
                    to_rest(arm, off, (lo, hi))
                break
            q = lf.ticks_to_q(arm.present_ticks(), off)
            if not a.dry_run:
                arm.profile(a.acc, a.vel)
            stop = ApproachStop(q[:4], max_steps=a.max_steps)
            writer.start()
            goal4, reason, lat = q[:4].copy(), None, []
            pre = Prefetch(pol, task)
            bgr = cam.bgr
            chunk, c0 = pol.chunk(bgr[:, :, ::-1], q[:4], task), 0  # first chunk: wait for it
            lat.append(pol.last_ms)
            step, old, o0, switch, path, goal_prev = 0, None, 0, 0, None, goal4.copy()
            t_next = time.monotonic()
            print("running (Enter = stop)", flush=True)
            while reason is None:
                now = time.monotonic()
                if now < t_next:
                    time.sleep(t_next - now)
                t_next += period
                if enter_pressed():
                    reason = "operator"
                    break
                ticks = arm.present_ticks()
                q = lf.ticks_to_q(ticks, off)
                bgr, cam_t = cam.bgr, cam.t
                # ask for the next chunk a few steps before the current one has run --replan steps;
                # it is used from the step it was asked at (actions it would have taken meanwhile are skipped)
                if not pre.busy() and pre.result is None and step - c0 >= max(1, a.replan - 4):
                    pre.start(bgr[:, :, ::-1], q[:4], step)
                if pre.result is not None and step - c0 >= a.replan:
                    old, o0 = chunk, c0
                    chunk, c0, ms = pre.result
                    pre.result = None
                    lat.append(ms)
                    switch = step
                    path = None
                k = min(step - c0, len(chunk) - 1)
                act = chunk[k]
                if a.smooth == "spline":
                    # one smooth path per chunk: continues the goals already sent, ends exactly on the chunk's end
                    if path is None:
                        path = smooth_path(goal_prev, goal4, chunk[k:], a.lam)
                    act = path[min(step - switch, len(path) - 1)]
                # blend: the new chunk starts from the (lagging) measured pose, so it can jump back against the
                # old one; cross-fade from the old chunk to the new one over --blend steps
                elif old is not None and step - switch < a.blend:
                    w = (step - switch + 1) / (a.blend + 1)
                    act = (1 - w) * old[min(step - o0, len(old) - 1)] + w * act
                target = np.clip(act, goal4 - a.max_step, goal4 + a.max_step)
                goal_prev, goal4 = goal4, np.clip(target, lo, hi)
                step += 1
                if not a.dry_run:
                    g = lf.q_to_ticks(np.concatenate([goal4, [0.0]]), off)
                    g[4] = ticks[4]  # gripper untouched
                    arm.goal(g)
                writer.add(bgr, q[:4], goal4, time.monotonic(), cam_t)
                reason = stop.update(goal4)
            steps = stop.steps
            print(f"stopped: {reason} after {steps} steps ({steps / a.hz:.1f} s), "
                  f"chunk latency median {np.median(lat):.0f} ms", flush=True)
            r = ask("result  s = success, f = failed, d = discard: ", {"s", "f", "d"})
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
                w.writerow([datetime.now().isoformat(timespec="seconds"), name, a.scenario, task, int(r == "s"),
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
