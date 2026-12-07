"""Leader-follower arm teleoperation for imitation datasets (run on each robot's Pi, no ROS arm driver running).

  leader   : torque off, reads its joints from OpenCR and streams them over UDP. Nothing else.
  follower : receives the leader joints and follows their *change* from a common start pose:
                 target = follower_start + (leader_now - leader_start)      (joints 1-4)
             so assembly offsets between the two arms cancel. The gripper is not synced: the VLA only does the
             approach, gripper open/close and the grasp check run outside it, so the follower gripper holds where it
             is at z (open it before). While recording it bundles, at --fps, the wrist camera colour image, the
             follower joints 1-4 (state), the target joints 1-4 (action) and the follower arm Present Current
             [A] (current, kept in data.npz, not a policy input), and writes
             episodes in the format learning/smolvla/to_lerobot.py reads:
                 <out>/episodes/ep_00000/{rgb/00000.jpg..., data.npz, meta.json}

Both arms are the same model with the same joint directions. Start: launch the follower with both arms in the same
pose (e.g. both folded), open the follower gripper, press x (both arms move under torque to the start pose), take
hold of the leader, press z (leader torque off, both start values
captured, the follower target starts at its own pose so nothing jumps).

    # leader Pi (pa10)
    python3 learning/teleop/leader_follower.py leader --follower <follower IP>
    # follower Pi: camera driver first (ROS topic), then
    ros2 launch realsense2_camera rs_launch.py camera_namespace:='' camera_name:=camera rgb_camera.color_profile:=640,480,30
    python3 learning/teleop/leader_follower.py follower --out ~/teleop_data/run1 --task "pick up the can"

Follower keys (single key in the terminal dashboard; letter + Enter with --plain):
    b  both arms back to the folded rest pose (driver arm_rest_positions), same way as x
    x  both arms turn torque on and move slowly: the follower to --start-pose, the leader by the same change from
       the launch pose (both arms must be in the same pose when the follower starts); then hold the leader
    z  release the leader (torque off), capture both start values and start following; again to re-zero
    r  start recording an episode          s  stop, save as success      f  stop, save as failed
    d  stop, discard                       h  hold (stop following)      q  quit (torque stays on, holds pose)
The dashboard shows the mode (IDLE / FOLLOW / REC) as a coloured banner, leader and camera health, joint values
and a log of every key. When saving, still frames before the first motion are cut and only --keep-still (5 = 0.5 s)
still frames are kept after the last motion, so just press s when done; no need to time the pause.

The ROS hardware launch (robot.launch.py) must not run on either side: it owns the OpenCR port.
--bus auto picks the OpenCR control table (TurtleBot3 firmware, ID 200) when it answers, otherwise talks to the
motors 11-15 directly (OpenCR flashed with the usb_to_dxl bridge). The follower may run on a PC with the OpenCR
plugged in by USB; the camera then comes from the robot Pi (--image-topic over DDS, or see --camera-url).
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

JOINTS = ["joint1", "joint2", "joint3", "joint4", "gripper_left_joint"]  # leader packet / bus order
ARM_JOINTS = JOINTS[:4]  # what episodes store (approach only, no gripper)
# URDF limits (turtlebot3_manipulation_system.ros2_control.xacro arm_limits, open_manipulator_x gripper)
# joint1..4 limits per robot (turtlebot3_manipulation.urdf.xacro arm_limits, wrist D435): team = 12-02 measured range,
# mine = OMX limits, except joint3 lower -1.08 like team so the observation pose (joint3 -1.072) is reachable; the
# mission uses that pose on both robots.
ROBOT_LIMITS = {
    # team joint2 lower -2.10 instead of -1.79 so the folded rest pose (-2.05, driver arm_rest_positions) is reachable
    "team": (np.array([-1.52, -2.10, -1.08, -0.567]), np.array([1.52, 1.57, math.pi * 0.5, 2.083])),
    "mine": (np.array([-math.pi * 0.9, -math.pi * 0.68, -1.08, -1.30]),
             np.array([math.pi * 0.9, math.pi * 0.5, math.pi * 0.5, math.pi * 0.65])),
}
LOWER, UPPER = ROBOT_LIMITS["mine"]
# Motor angle at each URDF joint zero (same values as the driver xacro, robot launch argument)
ROBOT_OFFSETS = {"team": np.array([math.pi / 2, 0.0, 0.0, -0.733]), "mine": np.zeros(4)}
GRIPPER_RAD_TO_M = -0.015  # opencr_definitions.hpp grippers::RAD_TO_METER

# OpenCR control table (opencr_control_table.hpp)
ADDR_HEARTBEAT = 19
ADDR_TORQUE_JOINTS = 199
ADDR_GOAL_JOINTS, ADDR_GOAL_GRIPPER = 200, 216
ADDR_GOAL_WRITE_JOINTS, ADDR_GOAL_WRITE_GRIPPER = 220, 221
ADDR_PRESENT = 224  # joint1..4, gripper: 5 x int32
ADDR_PRESENT_CURRENT = 264  # joint1..4, gripper: 5 x int16 Present Current
AMPERE_PER_CURRENT = 0.00269  # XM430 Present Current unit
ADDR_PROFILE_ACC, ADDR_PROFILE_ACC_GRIPPER, ADDR_PROFILE_ACC_WRITE = 284, 300, 304
ADDR_PROFILE_VEL, ADDR_PROFILE_VEL_GRIPPER, ADDR_PROFILE_VEL_WRITE = 308, 324, 328
ADDR_GOAL_CURRENT_GRIPPER, ADDR_GOAL_CURRENT_WRITE_GRIPPER = 340, 343
GRIPPER_GOAL_CURRENT = 80

PACKET = struct.Struct("<Id5f")  # seq, leader time, joint1..4 (rad), gripper (m)
# follower -> leader commands on udp_port + 1: GOTO + joint1..4 (URDF rad) = torque on and move there slowly,
# FREE = torque off (the operator holds the arm), HOLD = torque on where it stands (tools/arm_torque.py). Lets both arms start from the same pose under torque.
CMD_GOTO = struct.Struct("<4s4f")
REST_POSE = [0.0, -2.05, 1.50, 0.62]  # folded arm (driver arm_rest_positions), where it settles without torque
START_POSE = [0.0, -0.446, -1.072, 1.985]  # real observation pose (mission.yaml arm.observe_pose), camera 57 deg down
GOTO_ACC, GOTO_VEL = 10, 40            # slow profile for the move to the start pose


# ---------------------------------------------------------------- units
def ticks_to_q(ticks, offsets):
    """5 OpenCR ticks -> URDF joint1..4 (rad, minus the robot's zero offsets) and gripper (m)."""
    rad = (np.asarray(ticks, float) - 2048) * 2 * math.pi / 4096
    return np.concatenate([rad[:4] - offsets, [rad[4] * GRIPPER_RAD_TO_M]])


def q_to_ticks(q, offsets):
    q = np.asarray(q, float)
    rad = np.concatenate([q[:4] + offsets, [q[4] / GRIPPER_RAD_TO_M]])
    return np.round(rad * 4096 / (2 * math.pi) + 2048).astype(np.int32)


def follow_target(follower_start, leader_start, leader_now, limits=None):
    """Follower goal from the leader's change since the common start pose, joints 1-4 clamped to the URDF limits.

    The gripper keeps the follower's start value: it is not part of the approach the VLA learns (and its zero differs
    between the arms, pa01 reads -0.034 m closed)."""
    target = np.asarray(follower_start, float).copy()
    lo, hi = limits or (LOWER, UPPER)
    target[:4] = np.clip(target[:4] + (np.asarray(leader_now)[:4] - np.asarray(leader_start)[:4]), lo, hi)
    return target


# ---------------------------------------------------------------- OpenCR (DYNAMIXEL protocol 2.0, ID 200)
def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


# Motor bus speed. The usb_to_dxl bridge applies the USB baud to the motor bus; the TurtleBot3 firmware ignores it.
# LogiCat standard is the Waffle 3 Mbps bus (logicat_waffle3 firmware, all motors Baud Rate 5); 1 Mbps for stock robots.
MOTOR_BAUD = 3000000


def open_port(port=None, baud=MOTOR_BAUD):
    import serial
    s = serial.Serial(port or sorted(glob.glob("/dev/ttyACM*"))[0], baud, timeout=0.1)
    time.sleep(0.2)
    return s


class Protocol2:
    """DYNAMIXEL protocol 2.0 over a serial port shared by several IDs."""

    def __init__(self, serial_port):
        self.s = serial_port
        self.lock = threading.Lock()

    def _status(self):
        head = self.s.read(9)
        if len(head) < 9 or head[:4] != b"\xff\xff\xfd\x00":
            raise RuntimeError(f"no status packet ({head!r})")
        rest = self.s.read(struct.unpack("<H", head[5:7])[0] - 2)
        if head[8]:
            raise RuntimeError(f"ID {head[4]} error 0x{head[8]:02x}")
        return head[4], rest[:-2]

    def txrx(self, dxl_id, instr, params, replies=1):
        body = bytes([0xFF, 0xFF, 0xFD, 0x00, dxl_id]) + struct.pack("<H", len(params) + 3) + bytes([instr]) + params
        with self.lock:
            self.s.reset_input_buffer()
            self.s.write(body + struct.pack("<H", crc16(body)))
            return [self._status() for _ in range(replies)]

    def read(self, dxl_id, addr, length):
        return self.txrx(dxl_id, 0x02, struct.pack("<HH", addr, length))[0][1]

    def write(self, dxl_id, addr, data: bytes):
        self.txrx(dxl_id, 0x03, struct.pack("<H", addr) + data)

    def sync_read(self, ids, addr, length):
        replies = dict(self.txrx(0xFE, 0x82, struct.pack("<HH", addr, length) + bytes(ids), replies=len(ids)))
        return [replies[i] for i in ids]

    def sync_write(self, ids, addr, datas):
        """Broadcast write, no status packets."""
        length = len(datas[0])
        params = struct.pack("<HH", addr, length) + b"".join(bytes([i]) + d for i, d in zip(ids, datas))
        body = bytes([0xFF, 0xFF, 0xFD, 0x00, 0xFE]) + struct.pack("<H", len(params) + 3) + bytes([0x83]) + params
        with self.lock:
            self.s.write(body + struct.pack("<H", crc16(body)))


class OpenCR:
    """TurtleBot3 manipulation firmware: one control table at ID 200 (as the ROS hardware driver uses)."""

    def __init__(self, port=None, dxl_id=200, bus=None):
        self.bus = bus or Protocol2(open_port(port))
        self.id = dxl_id

    def read(self, addr, length):
        return self.bus.read(self.id, addr, length)

    def write(self, addr, data: bytes):
        self.bus.write(self.id, addr, data)

    def write_u8(self, addr, v):
        self.write(addr, bytes([v]))

    def heartbeat(self, count):
        self.write_u8(ADDR_HEARTBEAT, count)

    def present_ticks(self):
        return np.array(struct.unpack("<5i", self.read(ADDR_PRESENT, 20)))

    def present_current(self):
        """Present Current of joint1..4 and the gripper [A]."""
        return np.array(struct.unpack("<5h", self.read(ADDR_PRESENT_CURRENT, 10))) * AMPERE_PER_CURRENT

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


class DxlMotors:
    """OpenCR running the usb_to_dxl bridge: talk to the XM430 motors (IDs 11-15) directly.

    Same interface as OpenCR. Operating modes are left as configured (joints position/extended position,
    gripper current-based position); only RAM items are written."""

    IDS = [11, 12, 13, 14, 15]
    TORQUE, GOAL_CURRENT, PROFILE_ACC, PROFILE_VEL, GOAL_POS, PRESENT_POS = 64, 102, 108, 112, 116, 132
    PRESENT_CURRENT = 126

    def __init__(self, port=None, bus=None):
        self.bus = bus or Protocol2(open_port(port))

    def present_ticks(self):
        return np.array([struct.unpack("<i", d)[0] for d in self.bus.sync_read(self.IDS, self.PRESENT_POS, 4)])

    def present_current(self):
        """Present Current of joint1..4 and the gripper [A]."""
        raw = self.bus.sync_read(self.IDS, self.PRESENT_CURRENT, 2)
        return np.array([struct.unpack("<h", d[:2])[0] for d in raw]) * AMPERE_PER_CURRENT

    def torque(self, on):
        for i in self.IDS:
            self.bus.write(i, self.TORQUE, bytes([1 if on else 0]))

    def goal(self, ticks):
        self.bus.sync_write(self.IDS, self.GOAL_POS, [struct.pack("<i", int(t)) for t in ticks])

    def profile(self, acc, vel, gripper_acc=20, gripper_vel=200):
        for i, (a_, v_) in zip(self.IDS, [(acc, vel)] * 4 + [(gripper_acc, gripper_vel)]):
            self.bus.write(i, self.PROFILE_ACC, struct.pack("<i", a_))
            self.bus.write(i, self.PROFILE_VEL, struct.pack("<i", v_))
        self.bus.write(self.IDS[4], self.GOAL_CURRENT, struct.pack("<h", GRIPPER_GOAL_CURRENT))

    def heartbeat(self, count):
        pass


def connect(port=None, kind="auto", baud=MOTOR_BAUD):
    """OpenCR control table (TurtleBot3 firmware, ID 200) or direct motors (usb_to_dxl bridge firmware)."""
    bus = Protocol2(open_port(port, baud))
    if kind == "opencr":
        return OpenCR(bus=bus)
    if kind == "dxl":
        return DxlMotors(bus=bus)
    try:
        bus.read(200, ADDR_TORQUE_JOINTS, 1)
        print("bus: OpenCR control table (ID 200)", flush=True)
        return OpenCR(bus=bus)
    except RuntimeError:
        bus.read(DxlMotors.IDS[0], DxlMotors.PRESENT_POS, 4)  # raises if the motors do not answer either
        print("bus: motors 11-15 directly (usb_to_dxl bridge)", flush=True)
        return DxlMotors(bus=bus)


# ---------------------------------------------------------------- episodes
def still_span(actions, move=0.005, keep_head=1, keep_tail=5):
    """Frame range [lo, hi) to keep: a frame "moves" when some joint changed by >= `move` rad since the previous
    frame (0.05 rad/s at 10 Hz). Still frames before the first motion are cut except `keep_head`; after the last
    motion only `keep_tail` still frames are kept (the 0.5 s pause the approach stop rule learns from)."""
    a = np.asarray(actions, float)
    if len(a) < 2:
        return 0, len(a)
    moving = np.flatnonzero(np.max(np.abs(np.diff(a, axis=0)), axis=1) >= move) + 1  # frame k moved from k-1
    if moving.size == 0:
        return 0, 0
    lo = max(0, moving[0] - keep_head)
    hi = min(len(a), moving[-1] + 1 + keep_tail)
    return lo, hi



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

    def add(self, bgr, state, action, t, current=None):
        """current: follower arm Present Current [A] at this frame (joint1..4), kept in data.npz, not a policy input."""
        cur = None if current is None else np.asarray(current, np.float32)
        self.frames.append((bgr, np.asarray(state, np.float32), np.asarray(action, np.float32), t, cur))

    def save(self, success, trim=-1):
        """Returns (episode dir, frames kept), or (None, 0) when empty. trim >= 0: cut still frames before the
        first motion (keeping one) and keep only `trim` still frames after the last motion (still_span)."""
        import cv2
        raw = len(self.frames)
        if trim >= 0 and self.frames:
            lo, hi = still_span(np.stack([f[2] for f in self.frames]), keep_tail=trim)
            self.frames = self.frames[lo:hi]
        if not self.frames:
            return None, 0
        ep = self.root / f"ep_{self.next:05d}"
        (ep / "rgb").mkdir(parents=True)
        for k, (bgr, *_rest) in enumerate(self.frames):
            cv2.imwrite(str(ep / "rgb" / f"{k:05d}.jpg"), bgr, [cv2.IMWRITE_JPEG_QUALITY, 95])
        t0 = self.frames[0][3]
        np.savez_compressed(ep / "data.npz",
                            state=np.stack([f[1] for f in self.frames]),
                            action=np.stack([f[2] for f in self.frames]),
                            timestamp=np.array([f[3] - t0 for f in self.frames], np.float32),
                            **({"current": np.stack([f[4] for f in self.frames])}
                               if all(f[4] is not None for f in self.frames) else {}))
        meta = dict(episode=self.next, success=bool(success), task=self.task, fps=self.fps,
                    frames=len(self.frames), joints=ARM_JOINTS, can_start=None, label=None,
                    source="leader_follower", raw_frames=raw, **self.meta_extra)
        (ep / "meta.json").write_text(json.dumps(meta, indent=1))
        self.next += 1
        kept, self.frames = len(self.frames), []
        return ep, kept


# ---------------------------------------------------------------- roles
def run_leader(a):
    cr = connect(a.port, a.bus, a.baud)
    offsets = ROBOT_OFFSETS[a.robot]
    cr.torque(False)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    dest = (a.follower, a.udp_port)
    cmd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd.bind(("0.0.0.0", a.udp_port + 1))
    cmd.setblocking(False)
    print(f"leader: torque off, streaming to {dest[0]}:{dest[1]} at {a.rate:g} Hz (Ctrl+C to stop)", flush=True)
    seq, period, last_print = 0, 1.0 / a.rate, 0.0
    try:
        while True:
            t = time.monotonic()
            try:
                data, _ = cmd.recvfrom(64)
                handle_leader_command(cr, offsets, data, ROBOT_LIMITS[a.robot])
            except BlockingIOError:
                pass
            q = ticks_to_q(cr.present_ticks(), offsets)
            sock.sendto(PACKET.pack(seq, time.time(), *q), dest)
            if seq % max(1, int(a.rate * 0.2)) == 0:  # every 0.2 s: TurtleBot3 firmware ignores motion without it
                cr.heartbeat((seq // max(1, int(a.rate * 0.2))) % 256)
            seq += 1
            if t - last_print > 1.0:
                print("leader q", np.round(q, 3), flush=True)
                last_print = t
            time.sleep(max(0.0, period - (time.monotonic() - t)))
    except KeyboardInterrupt:
        pass


PAIR_PATH = Path.home() / ".config" / "logicat" / "arm_pair.json"


def load_pair(path=PAIR_PATH):
    """Saved joint1..4 difference follower - leader (both arms in the same pose), or None."""
    try:
        return np.array(json.loads(Path(path).read_text())["delta"], float)
    except (OSError, KeyError, ValueError):
        return None


def pair_limits(delta, follower_robot, leader_robot):
    """joint1..4 range in follower joint values = the leader's limits shifted by the pair difference: the follower
    goes wherever the leader can go (the leader is the reference arm). Used for every follower goal and leader
    command. follower_robot is kept for the record only."""
    llo, lhi = ROBOT_LIMITS[leader_robot]
    d = np.asarray(delta, float)[:4]
    return llo + d, lhi + d


def load_pair_limits(path=PAIR_PATH):
    """(lower, upper) common joint1..4 range saved with the pair, or None."""
    try:
        lim = json.loads(Path(path).read_text())["limits"]
        return np.array(lim["lower"], float), np.array(lim["upper"], float)
    except (OSError, KeyError, ValueError, TypeError):
        return None


def save_pair(delta, path=PAIR_PATH, follower_robot="mine", leader_robot="mine", **info):
    """Saves the difference and the joint range taken from the leader (pair_limits)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    lo, hi = pair_limits(delta, follower_robot, leader_robot)
    path.write_text(json.dumps(dict(delta=[float(x) for x in delta[:4]],
                                    limits=dict(lower=[float(x) for x in lo], upper=[float(x) for x in hi]),
                                    follower_robot=follower_robot, leader_robot=leader_robot,
                                    saved=time.strftime("%Y-%m-%d %H:%M:%S"), **info), indent=1))
    return lo, hi


def move_to(arm, offsets, q4, limits):
    """Torque on and move joints 1-4 slowly to q4 (URDF rad), gripper kept; holds the present pose first."""
    ticks = arm.present_ticks()
    goal = q_to_ticks(np.concatenate([np.clip(q4, *limits), [0.0]]), offsets)
    goal[4] = ticks[4]
    arm.profile(GOTO_ACC, GOTO_VEL)
    arm.goal(ticks)
    arm.torque(True)
    arm.goal(goal)
    return ticks_to_q(goal, offsets)


def leader_start_pose(pose, follower_init, leader_init):
    """Leader joint1..4 goal for the start pose: the leader moves by the same change the follower makes from the
    common launch pose, so the leader's zero offsets cancel."""
    return np.asarray(leader_init)[:4] + (np.asarray(pose)[:4] - np.asarray(follower_init)[:4])


def handle_leader_command(cr, offsets, data, limits=None):
    if len(data) == CMD_GOTO.size and data[:4] == b"GOTO":
        pose = np.array(CMD_GOTO.unpack(data)[1:])
        ticks = cr.present_ticks()
        lo, hi = limits or (LOWER, UPPER)
        goal = q_to_ticks(np.concatenate([np.clip(pose, lo, hi), [0.0]]), offsets)
        goal[4] = ticks[4]  # gripper stays where it is
        cr.profile(GOTO_ACC, GOTO_VEL)
        cr.goal(ticks)      # hold the present pose first, so torque on does not jump to an old goal
        cr.torque(True)
        cr.goal(goal)
        print("leader: torque on, moving to", np.round(pose, 3), flush=True)
    elif data[:4] == b"FREE":
        cr.torque(False)
        print("leader: torque off (free)", flush=True)
    elif data[:4] == b"HOLD":
        cr.goal(cr.present_ticks())  # hold exactly where it is
        cr.torque(True)
        print("leader: torque on, holding", flush=True)


class LeaderRx:
    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.sock.settimeout(0.2)
        self.q, self.t, self.addr = None, 0.0, None
        self.port = port
        threading.Thread(target=self._loop, daemon=True).start()

    def send(self, data):
        """Command to the leader (its address is learned from its stream)."""
        if self.addr is None:
            return False
        self.sock.sendto(data, (self.addr, self.port + 1))
        return True

    def _loop(self):
        while True:
            try:
                data, addr = self.sock.recvfrom(64)
            except socket.timeout:
                continue
            if len(data) == PACKET.size:
                self.addr = addr[0]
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


class CameraMjpeg:
    """Latest frame from an MJPEG stream (tools/wrist_cam_mjpeg.py --no-crosshair on the robot Pi), as BGR."""

    def __init__(self, url):
        self.url = url
        self.bgr, self.t, self.reconnects = None, 0.0, 0
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def stop(self):
        """End the reader thread before exit (a thread killed inside cap.read() aborts the process)."""
        self.running = False
        self.thread.join(timeout=2.0)

    def _loop(self):
        import cv2
        while self.running:  # reconnect whenever the stream stops (Wi-Fi drops, server restart)
            cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
            fails = 0
            while fails < 20 and self.running:
                ok, img = cap.read()
                if ok:
                    self.bgr, self.t, fails = img, time.monotonic(), 0
                else:
                    fails += 1
                    time.sleep(0.05)
            cap.release()
            self.reconnects += 1
            time.sleep(0.5)

    def fresh(self, max_age):
        return self.bgr is not None and time.monotonic() - self.t < max_age


class Follower:
    """Follower state machine; front-ends (curses dashboard or plain lines) call command() and step()."""

    KEYS = {"x": "both to start pose", "b": "both to rest (folded)", "m": "free leader, follower to its pose", "c": "save pair (same pose now)",
            "z": "free leader + follow", "r": "record", "s": "save success",
            "f": "save failed", "d": "discard", "h": "hold", "q": "quit"}

    def __init__(self, a):
        self.a = a
        self.cr = connect(a.port, a.bus, a.baud)
        self.offsets = ROBOT_OFFSETS[a.robot]
        self.rx = LeaderRx(a.udp_port)
        self.cam = CameraMjpeg(a.camera_url) if a.camera_url else CameraRx(a.image_topic)
        self.writer = EpisodeWriter(a.out, a.task, a.fps, dict(follower_robot=a.robot))
        self.following = self.recording = False
        self.f_start = self.l_start = self.target = self.last_sent = None
        self.follower_q = None
        self.next_frame = self.next_hb = 0.0
        self.hb = 0
        self.skipped = 0
        self.saved = []  # (name, frames kept, success)
        self.log = []    # (time, message)
        self.leader_held = False
        # Pose reference between the arms: the saved pair difference (c / tools/arm_pair.py calibrate) if there is
        # one, else the launch pose (both arms assumed in the same pose when the follower starts). The leader's own
        # zero offsets never matter either way.
        self.f_init = ticks_to_q(self.cr.present_ticks(), self.offsets)
        self.l_init = None
        self.pair = load_pair(a.pair)
        # joint range = the leader's limits through the pair (saved with it); without a pair the follower's own limits
        self.limits = load_pair_limits(a.pair) or ROBOT_LIMITS[a.robot]
        self.say(f"reference: saved pair {a.pair}" if self.pair is not None else
                 "reference: launch pose of both arms (no saved pair; press c when both are in the same pose)")
        self.say("x: both to the start pose (follower gripper open), hold the leader, then z")

    @property
    def mode(self):
        return "REC" if self.recording else ("FOLLOW" if self.following else "IDLE")

    def say(self, msg):
        self.log.append((time.strftime("%H:%M:%S"), msg))
        del self.log[:-8]

    def command(self, c):
        """Returns False to quit."""
        t = time.monotonic()
        if c == "c":
            if self.recording or self.following:
                self.say("c: press h first (not while following)")
            elif not self.rx.fresh(0.3):
                self.say("c: no leader packets")
            else:
                fq = ticks_to_q(self.cr.present_ticks(), self.offsets)
                self.pair = fq[:4] - self.rx.q[:4]
                self.limits = save_pair(self.pair, self.a.pair, self.a.robot, self.a.leader_robot)
                self.f_init, self.l_init = fq, self.rx.q.copy()
                self.say(f"pair saved {np.round(self.pair, 3).tolist()} -> {self.a.pair}")
        elif c == "m":
            if self.recording or self.following:
                self.say("m: press h first (not while following)")
            elif self.l_init is None or not self.rx.fresh(0.3):
                self.say("m: no leader packets")
            else:
                if self.leader_held:  # m is for moving the leader by hand: release it if x/b left it held
                    self.rx.send(b"FREE")
                    self.leader_held = False
                self.target = move_to(self.cr, self.offsets, self.rx.q[:4] + self.delta(), self.limits)
                self.say("leader free; follower moved to the leader pose and holds it (z to follow)")
        elif c in ("x", "b"):
            name, pose = ("start pose", self.a.start_pose) if c == "x" else ("rest pose", REST_POSE)
            if self.recording:
                self.say(f"{c} ignored while recording (s/f/d first)")
            elif self.l_init is None:
                self.say(f"{c}: no leader packets yet")
            else:
                self.both_to(np.asarray(pose, float), name)
        elif c == "z":
            if self.recording:
                self.say("z ignored while recording (s/f/d first)")
            elif not self.rx.fresh(0.3):
                self.say("z: no leader packets")
            else:
                if self.leader_held:
                    self.rx.send(b"FREE")
                    self.leader_held = False
                    time.sleep(0.05)  # let the leader release before its start value is taken
                self.f_start = ticks_to_q(self.cr.present_ticks(), self.offsets)
                self.l_start = self.rx.q.copy()
                self.target, self.last_sent = self.f_start.copy(), None
                self.cr.profile(self.a.acc, self.a.vel)
                self.cr.goal(q_to_ticks(self.target, self.offsets))  # hold where it stands before torque on
                self.cr.torque(True)
                self.following = True
                self.say("zeroed, following")
        elif c == "h":
            if self.recording:
                self.say("h ignored while recording (s/f/d first)")
            else:
                self.following = False
                self.say("hold (follower keeps its pose)")
        elif c == "r":
            if not self.following:
                self.say("r: press z first")
            elif self.recording:
                self.say("already recording")
            else:
                self.writer.start()
                self.recording, self.next_frame, self.skipped = True, t, 0
                self.say(f"recording ep_{self.writer.next:05d}")
        elif c in ("s", "f", "d"):
            if not self.recording:
                self.say(f"{c}: not recording")
            else:
                self.recording = False
                if c == "d":
                    self.say(f"discarded ({len(self.writer.frames)} frames)")
                    self.writer.start()
                else:
                    n = len(self.writer.frames)
                    ep, kept = self.writer.save(c == "s", trim=self.a.trim)
                    if ep is None:
                        self.say("nothing to save (0 frames)")
                    else:
                        self.saved.append((ep.name, kept, c == "s"))
                        self.say(f"saved {ep.name} {'SUCCESS' if c == 's' else 'FAILED'}: {kept}/{n} frames kept")
        elif c == "q":
            if self.recording:
                self.say("recording dropped (not saved)")
            if self.leader_held:
                self.rx.send(b"FREE")
            return False
        return True

    def both_to(self, pose, name):
        """Both arms torque on and move slowly to `pose` (follower URDF joints 1-4); the leader gets the same pose
        through the pair difference. The leader stays held until z (or q)."""
        pose = np.clip(pose, *self.limits)
        self.following = False
        self.rx.send(CMD_GOTO.pack(b"GOTO", *(pose - self.delta())))
        self.leader_held = True
        self.target = move_to(self.cr, self.offsets, pose, self.limits)
        self.say(f"both arms moving to {name} {np.round(pose, 2).tolist()}; z to free the leader and follow")

    def delta(self):
        """joint1..4 follower - leader for the same pose."""
        return self.pair if self.pair is not None else self.f_init[:4] - self.l_init[:4]

    def step(self):
        a, t = self.a, time.monotonic()
        if self.l_init is None and self.rx.fresh(0.3):
            self.l_init = self.rx.q.copy()
            if self.pair is not None:
                self.f_init = np.concatenate([self.l_init[:4] + self.pair, self.f_init[4:]])
        if self.following and self.rx.fresh(a.stale):
            self.target = follow_target(self.f_start, self.l_start, self.rx.q, self.limits)
            ticks = q_to_ticks(self.target, self.offsets)
            if self.last_sent is None or np.any(np.abs(ticks - self.last_sent) >= 1):
                self.cr.goal(ticks)
                self.last_sent = ticks
        if t >= self.next_hb:
            self.cr.heartbeat(self.hb)
            self.hb, self.next_hb = (self.hb + 1) % 256, t + 0.2
        if self.recording and t >= self.next_frame:
            self.next_frame += 1.0 / a.fps
            self.follower_q = ticks_to_q(self.cr.present_ticks(), self.offsets)
            if not self.cam.fresh(0.2) or not self.rx.fresh(a.stale):
                self.skipped += 1
            else:
                self.writer.add(self.cam.bgr, self.follower_q[:4], self.target[:4], time.time(),
                                self.cr.present_current()[:4])
        elif t >= self.next_frame:  # refresh the shown follower pose ~10 Hz when not recording
            self.next_frame = t + 0.1
            self.follower_q = ticks_to_q(self.cr.present_ticks(), self.offsets)


def run_plain(fol, period):
    cmds = []
    threading.Thread(target=lambda: [cmds.append(line.strip().lower()) for line in sys.stdin], daemon=True).start()
    shown, last_status = 0, 0.0
    while True:
        t = time.monotonic()
        while cmds:
            if not fol.command(cmds.pop(0)):
                print("quit; torque left on (arm holds its pose)", flush=True)
                return
        fol.step()
        for when, msg in fol.log[shown - len(fol.log):] if len(fol.log) > shown else []:
            print(f"{when} {msg}", flush=True)
        shown = len(fol.log)
        if t - last_status > 2.0:
            print(f"[{fol.mode}] leader {'ok' if fol.rx.fresh(fol.a.stale) else 'STALE'} "
                  f"camera {'ok' if fol.cam.fresh(0.5) else 'none'} frames {len(fol.writer.frames)}", flush=True)
            last_status = t
        time.sleep(max(0.0, period - (time.monotonic() - t)))


def run_dashboard(fol, period):
    import curses

    def ui(scr):
        curses.curs_set(0)
        scr.nodelay(True)
        curses.start_color()
        curses.use_default_colors()
        for k, c in enumerate([curses.COLOR_WHITE, curses.COLOR_GREEN, curses.COLOR_RED, curses.COLOR_YELLOW], 1):
            curses.init_pair(k, curses.COLOR_BLACK, c)
            curses.init_pair(10 + k, c, -1)
        mode_color = {"IDLE": 1, "FOLLOW": 2, "REC": 3}
        last_draw = 0.0
        while True:
            t = time.monotonic()
            ch = scr.getch()
            while ch != -1:
                if 0 < ch < 256 and chr(ch).lower() in Follower.KEYS:
                    if not fol.command(chr(ch).lower()):
                        return
                ch = scr.getch()
            fol.step()
            if t - last_draw > 0.1:
                last_draw = t
                draw(scr, mode_color)
            time.sleep(max(0.0, period - (time.monotonic() - t)))

    def draw(scr, mode_color):
        scr.erase()
        h, w = scr.getmaxyx()

        def put(y, x, text, attr=0):
            if 0 <= y < h and x < w:
                scr.addnstr(y, x, text, max(0, w - x - 1), attr)

        mode = fol.mode
        banner = f"  {mode}  "
        if mode == "REC":
            banner += f" ep_{fol.writer.next:05d}  {len(fol.writer.frames)} frames  " \
                      f"{len(fol.writer.frames) / fol.a.fps:4.1f} s "
        put(0, 0, banner.ljust(w - 1), curses.color_pair(mode_color[mode]) | curses.A_BOLD)
        ok = curses.color_pair(12) | curses.A_BOLD
        bad = curses.color_pair(13) | curses.A_BOLD
        lead, cam = fol.rx.fresh(fol.a.stale), fol.cam.fresh(0.5)
        put(2, 2, "leader ")
        put(2, 9, "OK  " if lead else "STALE", ok if lead else bad)
        put(2, 18, "camera ")
        put(2, 25, "OK  " if cam else "NONE", ok if cam else bad)
        put(2, 34, "leader arm ")
        put(2, 45, "HELD (motor)" if fol.leader_held else "free (hand)", bad if fol.leader_held else ok)
        if fol.recording and fol.skipped:
            put(2, 60, f"skipped frames {fol.skipped}", bad)
        put(3, 2, f"task \"{fol.a.task}\"   out {fol.writer.root}")
        put(5, 2, "              joint1  joint2  joint3  joint4  gripper")

        def row(y, name, q):
            put(y, 2, f"{name:<12}" + ("" if q is None else "".join(f"{v:8.3f}" for v in q)))
        row(6, "leader", fol.rx.q)
        row(7, "follower", fol.follower_q)
        row(8, "target", fol.target)
        n_ok = sum(1 for _, _, s in fol.saved if s)
        put(10, 2, f"saved this session: {len(fol.saved)} ({n_ok} success)   next ep_{fol.writer.next:05d}")
        for k, (name, kept, s) in enumerate(fol.saved[-3:]):
            put(11 + k, 4, f"{name}  {kept} frames  {'success' if s else 'failed'}")
        put(15, 2, "log", curses.A_BOLD)
        for k, (when, msg) in enumerate(fol.log[-6:]):
            put(16 + k, 4, f"{when}  {msg}")
        keys = "   ".join(f"[{k}] {v}" for k, v in Follower.KEYS.items())
        put(h - 1, 0, keys.ljust(w - 1), curses.color_pair(14) | curses.A_REVERSE)
        scr.refresh()

    curses.wrapper(ui)
    print("quit; torque left on (arm holds its pose)")


def run_follower(a):
    import os
    os.environ.setdefault("OPENCV_LOG_LEVEL", "ERROR")
    os.environ.setdefault("OPENCV_FFMPEG_LOGLEVEL", "-8")  # quiet
    dashboard = not a.plain and sys.stdout.isatty()
    if dashboard:
        # Library warnings (OpenCV/FFmpeg on stream hiccups) write straight to fd 2 and would scribble over the
        # dashboard: send fd 2 to a log file while it runs.
        log = Path(a.out) / "follower_stderr.log"
        log.parent.mkdir(parents=True, exist_ok=True)
        saved_err = os.dup(2)
        os.dup2(os.open(log, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644), 2)
    fol = Follower(a)
    period = 1.0 / a.rate
    try:
        if dashboard:
            run_dashboard(fol, period)
        else:
            run_plain(fol, period)
    finally:
        if hasattr(fol.cam, "stop"):
            fol.cam.stop()
        if dashboard:
            os.dup2(saved_err, 2)
            print(f"library messages: {log}")
    sys.stdout.flush()
    os._exit(0)  # skip interpreter teardown of daemon threads (camera/ROS), which can abort


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="role", required=True)
    for name in ("leader", "follower"):
        p = sub.add_parser(name)
        p.add_argument("--port", help="OpenCR serial port (default first /dev/ttyACM*)")
        p.add_argument("--robot", choices=sorted(ROBOT_OFFSETS), default="mine",
                       help="joint zero offsets of this robot (as the bringup robot argument)")
        p.add_argument("--baud", type=int, default=MOTOR_BAUD, help="motor bus speed for --bus dxl (default 3 Mbps)")
        p.add_argument("--bus", choices=["auto", "opencr", "dxl"], default="auto",
                       help="opencr = TurtleBot3 firmware table at ID 200, dxl = motors 11-15 via usb_to_dxl bridge")
        p.add_argument("--udp-port", type=int, default=5555)
        p.add_argument("--rate", type=float, default=50.0, help="loop rate [Hz]")
    lp = sub.choices["leader"]
    lp.add_argument("--follower", required=True, help="follower Pi IP")
    fp = sub.choices["follower"]
    fp.add_argument("--out", type=Path, required=True, help="run directory (episodes/ is created inside)")
    fp.add_argument("--task", default="pick up the can")
    fp.add_argument("--fps", type=float, default=10.0, help="recording rate (sim datasets use 10)")
    fp.add_argument("--image-topic", default="/camera/color/image_raw")
    fp.add_argument("--camera-url", help="MJPEG stream instead of the ROS topic, e.g. http://<pi>:8080/stream "
                    "(follower on a PC: raw images do not survive DDS over Wi-Fi)")
    fp.add_argument("--stale", type=float, default=0.3, help="leader packets older than this [s] are ignored")
    fp.add_argument("--acc", type=int, default=20, help="joint profile acceleration while following")
    fp.add_argument("--vel", type=int, default=150, help="joint profile velocity while following")
    fp.add_argument("--keep-still", type=int, default=5, dest="trim",
                    help="frames of stillness kept at the end of an episode (the pause that teaches convergence); "
                         "longer still tails and still frames before the first motion are cut. -1 keeps everything")
    fp.add_argument("--start-pose", type=float, nargs=4, default=START_POSE, metavar=("J1", "J2", "J3", "J4"),
                    help="follower URDF joint1..4 [rad] for x; the leader moves by the same change from the "
                         "common launch pose (default: observation pose, mission.yaml arm.observe_pose)")
    fp.add_argument("--leader-robot", choices=sorted(ROBOT_OFFSETS), default="mine",
                    help="leader robot (its joint limits, shifted by the pair, become the range saved by c)")
    fp.add_argument("--pair", type=Path, default=PAIR_PATH,
                    help="saved follower-leader joint difference (written by c or tools/arm_pair.py calibrate)")
    fp.add_argument("--plain", action="store_true", help="line output and Enter-terminated keys instead of the dashboard")
    a = ap.parse_args(argv)
    (run_leader if a.role == "leader" else run_follower)(a)


if __name__ == "__main__":
    main()
