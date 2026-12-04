"""Find joint2-4 zero offsets from the floor plane seen by the wrist D435 (tools/camera_pose.py FK vs depth).

The arm visits a few poses around the observation pose, changing one of joint2-4 at a time. At each pose the floor
plane n.p + d = 0 is fitted in the color optical frame (5-frame median depth, jaw mask applied). With the right zero
offsets, FK(q + delta) maps that plane to a horizontal plane at one fixed height z0 in base_link for every pose.
Unknowns: delta2, delta3, delta4, z0. Joint2-4 share one axis direction, so the camera tilt only fixes their sum; the
camera position change between poses separates them. Each joint is also started at -45/0/+45 deg (an 8-bolt horn
mounted one hole off) and the best local fit is kept.

    source /opt/ros/lyrical/setup.bash; export ROS_DOMAIN_ID=42
    ~/.venvs/smolvla/bin/python tools/calibrate_zero.py measure out.npz     # moves the arm (slow), then fits
    ~/.venvs/smolvla/bin/python tools/calibrate_zero.py fit out.npz         # fit saved measurements again
"""
import argparse
import glob
import itertools
import struct
import sys
import time
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parent))
from camera_pose import ARM_IDS, JOINT_OFFSETS, CameraPose, add_robot_argument, read_arm_joints, set_robot  # noqa: E402
from floor_objects import fit_plane, points_from_depth  # noqa: E402

OBS = np.array([0.0, -0.446, -1.072, 1.985])  # observation pose with the joint4 offset applied
STEP = 0.2
POSES = [OBS] + [OBS + s * STEP * np.eye(4)[k] for k in (1, 2, 3) for s in (-1, 1)]


def crc(d):
    c = 0
    for b in d:
        c ^= b << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x8005) if c & 0x8000 else c << 1
            c &= 0xFFFF
    return c


class Arm:
    """Minimal DYNAMIXEL protocol 2.0 writer over the OpenCR usb_to_dxl bridge."""

    def __init__(self):
        import serial
        self.s = serial.Serial(sorted(glob.glob("/dev/ttyACM*"))[0], 1000000, timeout=0.1)

    def write(self, i, addr, value, size):
        body = bytes([0xFF, 0xFF, 0xFD, 0, i]) + struct.pack("<HBH", 3 + 2 + size, 3, addr)
        body += int(value).to_bytes(size, "little", signed=True)
        self.s.reset_input_buffer()
        self.s.write(body + struct.pack("<H", crc(body)))
        time.sleep(0.02)
        self.s.read(11)

    def goto(self, q, velocity=25):
        for i, qi, off in zip(ARM_IDS, q, JOINT_OFFSETS):
            self.write(i, 112, velocity, 4)  # profile velocity (0.229 rpm units)
            self.write(i, 64, 1, 1)  # torque on
            self.write(i, 116, round((qi + off) * 4096 / (2 * np.pi) + 2048), 4)


def measure(path):
    import rclpy
    from wrist_deproject import Receiver
    rclpy.init()
    node = rclpy.create_node("calibrate_zero")
    rx = Receiver(node)
    arm = Arm()
    rows = []
    for k, q in enumerate(POSES + [OBS]):
        arm.goto(q)
        t0 = time.time()
        while time.time() - t0 < 6:
            rclpy.spin_once(node, timeout_sec=0.05)
        if k == len(POSES):
            break
        rx.depths.clear()
        while len(rx.depths) < 5:
            rclpy.spin_once(node, timeout_sec=0.05)
        _, depth, K = rx.latest_stable()
        qm, _ = read_arm_joints()
        pts = points_from_depth(depth, K).reshape(-1, 3)
        pts = pts[(pts[:, 2] > 0.15) & (pts[:, 2] < 1.5)]
        n, d, ratio = fit_plane(pts, iters=400, tol=0.008)
        tilt = np.degrees(np.arccos(abs(n[1])))
        print(f"pose {k}: cmd {np.round(q, 3).tolist()} read {np.round(qm, 3).tolist()} "
              f"plane n {np.round(n, 3).tolist()} d {d:.3f} m inliers {ratio:.2f}", flush=True)
        rows.append(np.concatenate([qm, n, [d, ratio]]))
    np.savez(path, rows=np.array(rows))
    node.destroy_node()
    return np.array(rows)


def residuals(x, rows, cp):
    delta, z0 = np.r_[0.0, x[:3]], x[3]
    out = []
    for r in rows:
        T = cp.T(r[:4] + delta)
        nb = T[:3, :3] @ r[4:7]  # floor normal (toward camera) in base_link: should be +z
        out += [nb[0], nb[1], (T[2, 3] - r[7] - z0) / 0.02]  # height residual scaled: 2 cm ~ 1 rad weight
    return np.array(out)


def fit(rows):
    cp = CameraPose()
    q45 = np.radians(45)
    best = None
    for start in itertools.product((-q45, 0, q45), repeat=3):
        r = least_squares(residuals, np.r_[start, -0.1], args=(rows, cp))
        if best is None or r.cost < best.cost:
            best = r
    base = least_squares(lambda z: residuals(np.r_[0, 0, 0, z], rows, cp), [-0.1])
    res = best.fun.reshape(-1, 3)
    print("no offset: rms tilt %.1f deg, z0 %.3f m" % (
        np.degrees(np.sqrt((base.fun.reshape(-1, 3)[:, :2] ** 2).sum(1).mean())), base.x[0]))
    print("delta joint2-4 [deg]", np.round(np.degrees(best.x[:3]), 2).tolist(), "z0 %.3f m" % best.x[3])
    print("residual per pose: tilt [deg]", np.round(np.degrees(np.hypot(res[:, 0], res[:, 1])), 2).tolist(),
          "height [mm]", np.round(res[:, 2] * 20, 1).tolist())
    return best.x


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=["measure", "fit"])
    ap.add_argument("path", type=Path)
    add_robot_argument(ap)
    a = ap.parse_args()
    set_robot(a.robot)
    rows = measure(a.path) if a.mode == "measure" else np.load(a.path)["rows"]
    fit(rows)


if __name__ == "__main__":
    main()
