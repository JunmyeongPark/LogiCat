"""Leader-follower arm teleoperation for imitation datasets (run on each robot's Pi, no ROS arm driver running).

  leader   : torque off, reads its joints from OpenCR and streams them over UDP. Nothing else.
  follower : receives the leader joints and follows their *change* from a common start pose:
                 target = follower_start + (leader_now - leader_start)
             so assembly offsets between the two arms cancel. While recording it bundles, at --fps,
             the wrist camera colour image, the follower joints (state) and the target (action), and writes
             episodes in the format learning/smolvla/to_lerobot.py reads:
                 <out>/episodes/ep_00000/{rgb/00000.jpg..., data.npz, meta.json}

Both arms are the same model with the same joint directions. Start: put both arms in the same pose by hand, then
press z on the follower (it captures both start values and turns torque on where it stands, so nothing jumps).

    # leader Pi (pa10)
    python3 learning/teleop/leader_follower.py leader --follower <follower IP>
    # follower Pi: camera driver first (ROS topic), then
    ros2 launch realsense2_camera rs_launch.py camera_namespace:='' camera_name:=camera rgb_camera.color_profile:=640,480,30
    python3 learning/teleop/leader_follower.py follower --out ~/teleop_data/run1 --task "pick up the can"

Follower keys (type the letter, then Enter):
    z  capture start pose (both arms in the same pose) and start following; again to re-zero
    r  start recording an episode          s  stop, save as success      f  stop, save as failed
    d  stop, discard                       h  hold (stop following)      q  quit (torque stays on, holds pose)

The ROS hardware launch (robot.launch.py) must not run on either Pi: it owns the OpenCR port.
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import socket
import struct
import sys
import threading
import time
from pathlib import Path

import numpy as np

JOINTS = ["joint1", "joint2", "joint3", "joint4", "gripper_left_joint"]
# URDF limits (turtlebot3_manipulation_system.ros2_control.xacro arm_limits, open_manipulator_x gripper)
LOWER = np.array([-math.pi * 0.9, -math.pi * 0.68, -math.pi * 0.3, -math.pi * 0.57, -0.003])
UPPER = np.array([math.pi * 0.9, math.pi * 0.5, math.pi * 0.5, math.pi * 0.65, 0.0225])
# Motor angle at each URDF joint zero (same values as the driver xacro, robot launch argument)
ROBOT_OFFSETS = {"team": np.array([math.pi / 2, 0.0, 0.0, -0.733]), "mine": np.zeros(4)}
GRIPPER_RAD_TO_M = -0.015  # opencr_definitions.hpp grippers::RAD_TO_METER

# OpenCR control table (opencr_control_table.hpp)
ADDR_HEARTBEAT = 19
ADDR_TORQUE_JOINTS = 199
ADDR_GOAL_JOINTS, ADDR_GOAL_GRIPPER = 200, 216
ADDR_GOAL_WRITE_JOINTS, ADDR_GOAL_WRITE_GRIPPER = 220, 221
ADDR_PRESENT = 224  # joint1..4, gripper: 5 x int32
ADDR_PROFILE_ACC, ADDR_PROFILE_ACC_GRIPPER, ADDR_PROFILE_ACC_WRITE = 284, 300, 304
ADDR_PROFILE_VEL, ADDR_PROFILE_VEL_GRIPPER, ADDR_PROFILE_VEL_WRITE = 308, 324, 328
ADDR_GOAL_CURRENT_GRIPPER, ADDR_GOAL_CURRENT_WRITE_GRIPPER = 340, 343
GRIPPER_GOAL_CURRENT = 80

PACKET = struct.Struct("<Id5f")  # seq, leader time, joint1..4 (rad), gripper (m)


# ---------------------------------------------------------------- units
def ticks_to_q(ticks, offsets):
    """5 OpenCR ticks -> URDF joint1..4 (rad, minus the robot's zero offsets) and gripper (m)."""
    rad = (np.asarray(ticks, float) - 2048) * 2 * math.pi / 4096
    return np.concatenate([rad[:4] - offsets, [rad[4] * GRIPPER_RAD_TO_M]])


def q_to_ticks(q, offsets):
    q = np.asarray(q, float)
    rad = np.concatenate([q[:4] + offsets, [q[4] / GRIPPER_RAD_TO_M]])
    return np.round(rad * 4096 / (2 * math.pi) + 2048).astype(np.int32)


def follow_target(follower_start, leader_start, leader_now):
    """Follower goal from the leader's change since the common start pose, clamped to the URDF limits."""
    return np.clip(np.asarray(follower_start) + (np.asarray(leader_now) - np.asarray(leader_start)), LOWER, UPPER)


# ---------------------------------------------------------------- OpenCR (DYNAMIXEL protocol 2.0, ID 200)
def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class OpenCR:
    def __init__(self, port=None, dxl_id=200):
        import serial
        port = port or sorted(glob.glob("/dev/ttyACM*"))[0]
        self.s = serial.Serial(port, 1000000, timeout=0.1)
        self.id = dxl_id
        self.lock = threading.Lock()
        time.sleep(0.2)

    def _txrx(self, instr, params):
        body = bytes([0xFF, 0xFF, 0xFD, 0x00, self.id]) + struct.pack("<H", len(params) + 3) + bytes([instr]) + params
        with self.lock:
            self.s.reset_input_buffer()
            self.s.write(body + struct.pack("<H", crc16(body)))
            head = self.s.read(9)
            if len(head) < 9 or head[:4] != b"\xff\xff\xfd\x00":
                raise RuntimeError(f"OpenCR: no status packet ({head!r})")
            rest = self.s.read(struct.unpack("<H", head[5:7])[0] - 2)
        if head[8]:
            raise RuntimeError(f"OpenCR error 0x{head[8]:02x}")
        return rest[:-2]

    def read(self, addr, length):
        return self._txrx(0x02, struct.pack("<HH", addr, length))

    def write(self, addr, data: bytes):
        self._txrx(0x03, struct.pack("<H", addr) + data)

    def write_u8(self, addr, v):
        self.write(addr, bytes([v]))

    def present_ticks(self):
        return np.array(struct.unpack("<5i", self.read(ADDR_PRESENT, 20)))

    def torque(self, on):
        self.write_u8(ADDR_TORQUE_JOINTS, 1 if on else 0)

    def goal(self, ticks):
        self.write(ADDR_GOAL_JOINTS, struct.pack("<4i", *[int(t) for t in ticks[:4]]))
        self.write_u8(ADDR_GOAL_WRITE_JOINTS, 1)
        self.write(ADDR_GOAL_GRIPPER, struct.pack("<i", int(ticks[4])))
        self.write_u8(ADDR_GOAL_WRITE_GRIPPER, 1)

    def profile(self, acc, vel, gripper_acc=20, gripper_vel=200):
        self.write(ADDR_PROFILE_ACC, struct.pack("<4i", *[acc] * 4))
        self.write(ADDR_PROFILE_ACC_GRIPPER, struct.pack("<i", gripper_acc))
        self.write(ADDR_PROFILE_ACC_WRITE, b"\x01\x01")
        self.write(ADDR_PROFILE_VEL, struct.pack("<4i", *[vel] * 4))
        self.write(ADDR_PROFILE_VEL_GRIPPER, struct.pack("<i", gripper_vel))
        self.write(ADDR_PROFILE_VEL_WRITE, b"\x01\x01")
        self.write(ADDR_GOAL_CURRENT_GRIPPER, struct.pack("<h", GRIPPER_GOAL_CURRENT))
        self.write_u8(ADDR_GOAL_CURRENT_WRITE_GRIPPER, 1)


# ---------------------------------------------------------------- episodes
class EpisodeWriter:
    """Writes episodes in the sim/can_teacher.py layout that learning/smolvla/to_lerobot.py converts."""

    def __init__(self, out: Path, task, fps, meta_extra=None):
        self.root = Path(out) / "episodes"
        self.root.mkdir(parents=True, exist_ok=True)
        self.task, self.fps, self.meta_extra = task, fps, meta_extra or {}
        done = [int(p.name[3:]) for p in self.root.glob("ep_*") if (p / "meta.json").exists()]
        self.next = max(done) + 1 if done else 0
        self.frames = []

    def start(self):
        self.frames = []

    def add(self, bgr, state, action, t):
        self.frames.append((bgr, np.asarray(state, np.float32), np.asarray(action, np.float32), t))

    def save(self, success):
        import cv2
        if not self.frames:
            return None
        ep = self.root / f"ep_{self.next:05d}"
        (ep / "rgb").mkdir(parents=True)
        for k, (bgr, *_rest) in enumerate(self.frames):
            cv2.imwrite(str(ep / "rgb" / f"{k:05d}.jpg"), bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
        t0 = self.frames[0][3]
        np.savez_compressed(ep / "data.npz",
                            state=np.stack([f[1] for f in self.frames]),
                            action=np.stack([f[2] for f in self.frames]),
                            timestamp=np.array([f[3] - t0 for f in self.frames], np.float32))
        meta = dict(episode=self.next, success=bool(success), task=self.task, fps=self.fps,
                    frames=len(self.frames), joints=JOINTS, can_start=None, label=None,
                    source="leader_follower", **self.meta_extra)
        (ep / "meta.json").write_text(json.dumps(meta, indent=1))
        self.next += 1
        self.frames = []
        return ep


# ---------------------------------------------------------------- roles
def run_leader(a):
    cr = OpenCR(a.port)
    offsets = ROBOT_OFFSETS[a.robot]
    cr.torque(False)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (a.follower, a.udp_port)
    print(f"leader: torque off, streaming to {dest[0]}:{dest[1]} at {a.rate:g} Hz (Ctrl+C to stop)", flush=True)
    seq, period, last_print = 0, 1.0 / a.rate, 0.0
    try:
        while True:
            t = time.monotonic()
            q = ticks_to_q(cr.present_ticks(), offsets)
            sock.sendto(PACKET.pack(seq, time.time(), *q), dest)
            seq += 1
            if t - last_print > 1.0:
                print("leader q", np.round(q, 3), flush=True)
                last_print = t
            time.sleep(max(0.0, period - (time.monotonic() - t)))
    except KeyboardInterrupt:
        pass


class LeaderRx:
    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.sock.settimeout(0.2)
        self.q, self.t = None, 0.0
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(64)
            except socket.timeout:
                continue
            if len(data) == PACKET.size:
                self.q, self.t = np.array(PACKET.unpack(data)[2:]), time.monotonic()

    def fresh(self, max_age):
        return self.q is not None and time.monotonic() - self.t < max_age


class CameraRx:
    """Latest wrist colour frame from the ROS image topic (realsense2_camera), as BGR."""

    def __init__(self, topic):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        rclpy.init()
        self.node = rclpy.create_node("leader_follower_recorder")
        self.bgr, self.t = None, 0.0
        self.node.create_subscription(Image, topic, self._on_image, qos_profile_sensor_data)
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def _on_image(self, msg):
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        self.bgr = img[..., ::-1].copy() if msg.encoding == "rgb8" else img.copy()
        self.t = time.monotonic()

    def fresh(self, max_age):
        return self.bgr is not None and time.monotonic() - self.t < max_age


def run_follower(a):
    cr = OpenCR(a.port)
    offsets = ROBOT_OFFSETS[a.robot]
    rx = LeaderRx(a.udp_port)
    cam = CameraRx(a.image_topic)
    writer = EpisodeWriter(a.out, a.task, a.fps, dict(follower_robot=a.robot))
    cmds = []
    threading.Thread(target=lambda: [cmds.append(line.strip().lower()) for line in sys.stdin], daemon=True).start()

    following, recording = False, False
    f_start = l_start = target = None
    last_sent = None
    period, next_frame, next_hb, hb, last_status = 1.0 / a.rate, 0.0, 0.0, 0, 0.0
    print("follower: put both arms in the same pose, then type z + Enter", flush=True)
    while True:
        t = time.monotonic()
        while cmds:
            c = cmds.pop(0)
            if c == "z":
                if not rx.fresh(0.3):
                    print("no leader packets", flush=True)
                    continue
                f_start, l_start = ticks_to_q(cr.present_ticks(), offsets), rx.q.copy()
                target, last_sent = f_start.copy(), None
                cr.profile(a.acc, a.vel)
                cr.goal(q_to_ticks(target, offsets))  # hold where it stands before torque on
                cr.torque(True)
                following = True
                print("zeroed; following", np.round(f_start, 3), flush=True)
            elif c == "h":
                following = False
                print("hold", flush=True)
            elif c == "r":
                if not following:
                    print("press z first", flush=True)
                    continue
                writer.start()
                recording, next_frame = True, t
                print(f"recording ep_{writer.next:05d}", flush=True)
            elif c in ("s", "f", "d"):
                if recording:
                    recording = False
                    if c == "d":
                        writer.start()
                        print("discarded", flush=True)
                    else:
                        n = len(writer.frames)
                        print(f"saved {writer.save(c == 's')} ({n} frames)", flush=True)
            elif c == "q":
                if recording:
                    print("recording dropped (not saved)", flush=True)
                print("quit; torque left on (arm holds its pose)", flush=True)
                return

        if following and rx.fresh(a.stale):
            target = follow_target(f_start, l_start, rx.q)
            ticks = q_to_ticks(target, offsets)
            if last_sent is None or np.any(np.abs(ticks - last_sent) >= 1):
                cr.goal(ticks)
                last_sent = ticks
        if t >= next_hb:
            cr.write_u8(ADDR_HEARTBEAT, hb)
            hb, next_hb = (hb + 1) % 256, t + 0.2

        if recording and t >= next_frame:
            next_frame += 1.0 / a.fps
            if not cam.fresh(0.2) or not rx.fresh(a.stale):
                print("frame skipped (camera or leader stale)", flush=True)
            else:
                writer.add(cam.bgr, ticks_to_q(cr.present_ticks(), offsets), target, time.time())
        if t - last_status > 2.0:
            state = "REC" if recording else ("follow" if following else "idle")
            print(f"[{state}] leader {'ok' if rx.fresh(a.stale) else 'STALE'} "
                  f"camera {'ok' if cam.fresh(0.5) else 'none'} frames {len(writer.frames)}", flush=True)
            last_status = t
        time.sleep(max(0.0, period - (time.monotonic() - t)))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="role", required=True)
    for name in ("leader", "follower"):
        p = sub.add_parser(name)
        p.add_argument("--port", help="OpenCR serial port (default first /dev/ttyACM*)")
        p.add_argument("--robot", choices=sorted(ROBOT_OFFSETS), default="team",
                       help="joint zero offsets of this robot (as the bringup robot argument)")
        p.add_argument("--udp-port", type=int, default=5555)
        p.add_argument("--rate", type=float, default=50.0, help="loop rate [Hz]")
    lp = sub.choices["leader"]
    lp.add_argument("--follower", required=True, help="follower Pi IP")
    fp = sub.choices["follower"]
    fp.add_argument("--out", type=Path, required=True, help="run directory (episodes/ is created inside)")
    fp.add_argument("--task", default="pick up the can")
    fp.add_argument("--fps", type=float, default=10.0, help="recording rate (sim datasets use 10)")
    fp.add_argument("--image-topic", default="/camera/color/image_raw")
    fp.add_argument("--stale", type=float, default=0.3, help="leader packets older than this [s] are ignored")
    fp.add_argument("--acc", type=int, default=20, help="joint profile acceleration while following")
    fp.add_argument("--vel", type=int, default=150, help="joint profile velocity while following")
    a = ap.parse_args(argv)
    (run_leader if a.role == "leader" else run_follower)(a)


if __name__ == "__main__":
    main()
