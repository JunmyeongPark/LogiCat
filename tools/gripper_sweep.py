#!/usr/bin/env python3
"""Gripper Goal Current sweep (run on the Pi, robot attached, gripper in Operating Mode 5).

Starts the bringup once, then for each Goal Current level (weak -> strong) sets the hardware
plugin parameter gripper_goal_current and checks the plugin log line that it was written.
Relaunching per level is avoided on purpose: stopping the bringup turns arm torque off and the arm drops.
Per object: open, you place the object, close, record /joint_states (gripper effort = motor
current in A), then you judge the grasp:  o = held safely, s = slipped/dropped, c = crushed.
An object is skipped at higher levels once it was crushed.

Output: ~/grip_runs/<timestamp>/ with meta.json, trials.csv, ts/<raw>_<object>.csv, bringup.log.
Make the plots/report on the PC with tools/gripper_report.py.

  source ~/LogiCat_ws/install/setup.bash
  python3 ~/LogiCat_ws/src/LogiCat/tools/gripper_sweep.py --objects can pet carton --kind practice
"""
import argparse
import csv
import datetime
import json
import os
import select
import signal
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

JOINT = 'gripper_left_joint'
OPEN, CLOSED = 0.0215, -0.010     # gripper_left_joint open value and lower limit [m] (turtlebot3_manipulation_description/README.md)
UNIT_A = 0.00269                  # XM430 current unit [A per raw]
MAX_RAW = 300                     # = MAX_GOAL_CURRENT in opencr_definitions.hpp (plugin clamps above)
MOVE_S = 1.5                      # trajectory duration for open/close
STEADY_WINDOW = (2.0, 3.0)        # s after the close command: window for the steady current
MAX_HOLD_S = 20.0                 # auto-open if no judgment by then (motor heating)
HW_NODE = '/turtlebot3manipulationsystem'
JUDGMENTS = {'o': 'ok', 's': 'slip', 'c': 'crush'}


class Gripper:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('gripper_sweep')
        self.pub = self.node.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
        self.node.create_subscription(JointState, '/joint_states', self._on_state, 50)
        self.samples, self.recording, self.t0 = [], False, 0.0
        self.last = None
        ex = SingleThreadedExecutor()
        ex.add_node(self.node)
        threading.Thread(target=ex.spin, daemon=True).start()

    def _on_state(self, msg):
        if JOINT not in msg.name:
            return
        i = msg.name.index(JOINT)
        effort = msg.effort[i] if i < len(msg.effort) else float('nan')
        self.last = (time.monotonic(), msg.position[i], effort)
        if self.recording:
            self.samples.append((self.last[0] - self.t0, msg.position[i], effort))

    def wait_ready(self, timeout=30.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            fresh = self.last and time.monotonic() - self.last[0] < 0.5
            if fresh and self.pub.get_subscription_count() > 0:
                return True
            time.sleep(0.2)
        return False

    def move(self, position):
        point = JointTrajectoryPoint(positions=[position], time_from_start=Duration(
            sec=int(MOVE_S), nanosec=int((MOVE_S % 1) * 1e9)))
        self.pub.publish(JointTrajectory(joint_names=[JOINT], points=[point]))

    def start_record(self):
        self.samples, self.t0, self.recording = [], time.monotonic(), True

    def stop_record(self):
        self.recording = False
        return self.samples


class Bringup:
    """ros2 launch in its own process group; its output goes to a log file and is scanned."""

    def __init__(self, raw, log_path):
        self.lock = threading.Condition()
        env = dict(os.environ, LOGICAT_GRIPPER_GOAL_CURRENT=str(raw))
        self.proc = subprocess.Popen(
            ['ros2', 'launch', 'turtlebot3_manipulation_bringup', 'robot.launch.py', 'mode:=hardware'],
            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        self.applied, self.ready, self.arm_error = None, threading.Event(), False
        self.log = open(log_path, 'w')
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.proc.stdout:
            self.log.write(line)
            if 'Set gripper goal current:' in line:
                with self.lock:
                    self.applied = int(line.split('Set gripper goal current:')[1].split('raw')[0])
                    self.lock.notify_all()
            elif 'Configured and activated all the parsed controllers' in line:
                self.ready.set()
            elif 'out of bounds' in line and not self.arm_error:
                self.arm_error = True
                print('  [WARN] 팔 관절이 URDF 한계 밖이라 arm_controller가 꺼졌습니다. 그리퍼 실험은 계속 가능합니다.')
        self.log.flush()

    def set_goal_current(self, raw, timeout=10.0):
        """Set the plugin parameter and wait for the plugin's own log line confirming the write."""
        with self.lock:
            self.applied = None
        r = subprocess.run(['ros2', 'param', 'set', HW_NODE, 'gripper_goal_current', str(raw)],
                           capture_output=True, text=True, timeout=30)
        if r.returncode != 0 or 'Set parameter successful' not in r.stdout:
            return f'ros2 param set failed: {r.stdout.strip()} {r.stderr.strip()}'
        with self.lock:
            if not self.lock.wait_for(lambda: self.applied == raw, timeout):
                return f'plugin did not confirm {raw} raw (last seen: {self.applied})'
        return None

    def stop(self):
        if self.proc.poll() is None:
            os.killpg(self.proc.pid, signal.SIGINT)
            try:
                self.proc.wait(20)
            except subprocess.TimeoutExpired:
                os.killpg(self.proc.pid, signal.SIGKILL)
                self.proc.wait()
        self.log.close()


def ask(prompt, timeout=None):
    """input() with an optional timeout; returns None on timeout."""
    print(prompt, end='', flush=True)
    if timeout is None:
        return sys.stdin.readline().strip().lower()
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    return sys.stdin.readline().strip().lower() if ready else None


def median_in(samples, lo, hi, col):
    vals = [s[col] for s in samples if lo <= s[0] <= hi and s[col] == s[col]]
    return statistics.median(vals) if vals else float('nan')


def run_trial(grip, raw, obj, ts_dir):
    grip.move(OPEN)
    time.sleep(MOVE_S + 0.5)
    key = ask(f'\n[{raw} raw / {raw * UNIT_A:.3f} A] "{obj}"를 그리퍼 사이에 놓고 Enter (k=건너뛰기, q=종료): ')
    if key in ('k', 'q'):
        return key
    grip.start_record()
    grip.move(CLOSED)
    time.sleep(STEADY_WINDOW[1])
    print('  잡고 있습니다. 물체를 손으로 살짝 당기거나 흔들어 보고 판정하세요.')
    judgment = None
    deadline = time.monotonic() + MAX_HOLD_S - STEADY_WINDOW[1]
    while judgment not in JUDGMENTS:
        left = deadline - time.monotonic()
        if left <= 0:
            print('\n  최대 유지 시간이 지나 그리퍼를 엽니다.')
            break
        judgment = ask('  판정 o=안정 s=미끄러짐/이탈 c=찌그러짐: ', timeout=left)
    samples = grip.stop_record()
    grip.move(OPEN)
    while judgment not in JUDGMENTS:
        judgment = ask('  판정 o=안정 s=미끄러짐/이탈 c=찌그러짐: ')
    note = ask('  메모(없으면 Enter): ')

    with open(ts_dir / f'{raw}_{obj}.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'position', 'current_A'])
        w.writerows(samples)
    # Sign follows the closing direction of the jaw, so report magnitudes.
    steady = abs(median_in(samples, *STEADY_WINDOW, 2))
    currents = [abs(s[2]) for s in samples if s[2] == s[2]]
    row = {
        'goal_raw': raw, 'goal_A': round(raw * UNIT_A, 4), 'object': obj,
        'steady_A': round(steady, 4), 'peak_A': round(max(currents), 4) if currents else '',
        'position': round(median_in(samples, *STEADY_WINDOW, 1), 5),
        'judgment': JUDGMENTS[judgment], 'note': note, 'samples': len(samples),
    }
    print(f'  정상 전류 {row["steady_A"]} A (목표 {row["goal_A"]} A), 위치 {row["position"]}, 판정 {row["judgment"]}')
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--objects', nargs='+', default=['can', 'pet', 'carton'])
    ap.add_argument('--levels', nargs='+', type=int, default=[30, 60, 90, 120, 160, 200, 250, 300],
                    help='Goal Current [raw, 1 = 2.69 mA], run weak to strong')
    ap.add_argument('--kind', choices=['practice', 'eval'], default='practice',
                    help='practice = 연습, eval = 평가용 단위 시험 (전체 공정 성공률에는 넣지 않음)')
    ap.add_argument('--out', default=str(Path.home() / 'grip_runs'))
    args = ap.parse_args()

    levels = sorted(set(args.levels))
    if levels[0] <= 0 or levels[-1] > MAX_RAW:
        sys.exit(f'levels must be within 1..{MAX_RAW} raw (plugin clamps above MAX_GOAL_CURRENT)')
    if subprocess.run(['pgrep', '-f', 'ros2_control_node'], capture_output=True).returncode == 0:
        sys.exit('bringup is already running. Stop it first (it would fight over /dev/ttyACM0).')

    run_dir = Path(args.out) / datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    (run_dir / 'ts').mkdir(parents=True)
    meta = {'objects': args.objects, 'levels_raw': levels, 'kind': args.kind, 'unit_A': UNIT_A,
            'open': OPEN, 'closed': CLOSED, 'steady_window_s': STEADY_WINDOW, 'max_hold_s': MAX_HOLD_S,
            'started': datetime.datetime.now().isoformat(timespec='seconds')}
    (run_dir / 'meta.json').write_text(json.dumps(meta, indent=2, ensure_ascii=False))
    print(f'결과 폴더: {run_dir}\n실험 중 팔과 그리퍼에 토크가 들어갑니다. 주변과 그리퍼 사이를 비워 두세요.')

    grip = Gripper()
    crushed, fields = set(), None
    print('\n=== bringup 시작 (팔·그리퍼 토크 ON) ===')
    bringup = Bringup(levels[0], run_dir / 'bringup.log')
    with open(run_dir / 'trials.csv', 'w', newline='') as f:
        try:
            for _ in range(120):
                if bringup.ready.wait(1) or bringup.proc.poll() is not None:
                    break
            if bringup.proc.poll() is not None:
                sys.exit(f'bringup이 종료됐습니다(워크스페이스 source 했나요?). 로그: {run_dir}/bringup.log')
            if not bringup.ready.is_set() or not grip.wait_ready():
                sys.exit(f'bringup이 준비되지 않았습니다. 로그: {run_dir}/bringup.log')
            for raw in levels:
                todo = [o for o in args.objects if o not in crushed]
                if not todo:
                    break
                err = bringup.set_goal_current(raw)
                if err:
                    sys.exit(f'Goal Current {raw} raw 적용 실패: {err}. 중단합니다.')
                print(f'\n=== Goal Current {raw} raw ({raw * UNIT_A:.3f} A) 적용 확인 ===')
                for obj in todo:
                    row = run_trial(grip, raw, obj, run_dir / 'ts')
                    if row == 'q':
                        return
                    if row == 'k':
                        continue
                    if fields is None:
                        fields = list(row)
                        writer = csv.DictWriter(f, fieldnames=fields)
                        writer.writeheader()
                    writer.writerow(row)
                    f.flush()
                    if row['judgment'] == 'crush':
                        crushed.add(obj)
        finally:
            grip.move(OPEN)
            time.sleep(MOVE_S)
            print('\nbringup을 종료합니다. 팔 토크가 꺼지니 팔을 손으로 받쳐 주세요.')
            ask('준비되면 Enter: ')
            bringup.stop()
    print(f'\n끝. PC로 가져가서 리포트를 만드세요:\n  rsync -a pi:{run_dir} ~/grip_runs/'
          f'\n  python3 tools/gripper_report.py ~/grip_runs/{run_dir.name}')


if __name__ == '__main__':
    main()
