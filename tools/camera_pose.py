"""Pose of the wrist D435 color camera (camera_color_optical_frame) in base_link, and camera -> base_link points.

The D435 lenses are not at the body center. The chain used here:
  base_link -> link1..link5 (URDF, joint angles) -> wrist_bracket -> camera_bottom_screw_frame (mount, pitch 30 deg)
  -> camera_link = depth origin / left IR lens: +10.6 mm forward, +17.5 mm left, +12.5 mm up from the bottom screw
     (Intel D435 catalog values, as in realsense2_description; already in our d435.urdf.xacro)
  -> color lens: factory extrinsics depth_to_color of this unit (t = 14.77 mm, read from
     /camera/wrist_d435/extrinsics/depth_to_color); --nominal uses the catalog 15 mm and identity rotation.
So the color lens sits about 32 mm to the left of the body center.

Joint angles: --joints j1 j2 j3 j4 (URDF rad), or read from the arm (OpenCR running usb_to_dxl, DYNAMIXEL ID 11-14):
rad = (tick - 2048) * 2pi/4096 - offset. The offset depends on the robot (--robot, as bringup's robot:=):
  team (default): (pi/2, 0, 0, -0.733), joint1 faces front at 270 deg, joint4 horn one 8-bolt hole (-42 deg) off;
  mine: (0, 0, 0, 0), assembled as shipped.
Signs of joint2-4 were checked against the camera image (2026-12-02): motor + = URDF +.

    source /opt/ros/lyrical/setup.bash && python3 tools/camera_pose.py                 # read the arm
    python3 tools/camera_pose.py --robot mine                                          # read our robot's arm
    python3 tools/camera_pose.py --joints 0 -0.446 -1.072 1.985                        # observation pose
"""
import argparse
import glob
import os
import struct
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
XACRO = REPO / "turtlebot3_manipulation_description" / "urdf" / "turtlebot3_manipulation.urdf.xacro"
# Joint zero offsets per robot, same values as the driver xacro (robot launch argument).
ROBOT_OFFSETS = {
    "team": np.array([np.pi / 2, 0.0, 0.0, -0.733]),  # joint1 turned 90 deg; joint4 horn one hole off (calibrate_zero.py)
    "mine": np.zeros(4),                               # assembled as shipped
}
JOINT_OFFSETS = ROBOT_OFFSETS["team"].copy()  # default; set_robot() changes it in place (importers see the change)


def set_robot(name):
    JOINT_OFFSETS[:] = ROBOT_OFFSETS[name]


def add_robot_argument(ap):
    ap.add_argument("--robot", choices=sorted(ROBOT_OFFSETS), default="team",
                    help="joint zero offsets of the robot read over USB (default team, as bringup)")
ARM_IDS = [11, 12, 13, 14]

# depth_to_color extrinsics of this D435 (p_color = R p_depth + t, optical frames), read 2026-12-02
DEPTH_TO_COLOR_R = np.array([[0.9999575614929199, -0.008098484016954899, -0.004394346382468939],
                             [0.008112451992928982, 0.9999620914459229, 0.003170168725773692],
                             [0.004368505906313658, -0.003205683082342148, 0.9999853372573853]])
DEPTH_TO_COLOR_T = np.array([0.014770671725273132, 5.914789289818145e-05, 0.00015821823035366833])
NOMINAL_R, NOMINAL_T = np.eye(3), np.array([0.015, 0.0, 0.0])


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle(axis, q):
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(q) * K + (1 - np.cos(q)) * K @ K


def tf(R=np.eye(3), t=(0, 0, 0)):
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, t
    return T


def render_urdf():
    """xacro our description without installing it: a temporary ament prefix points the package name at the repo."""
    with tempfile.TemporaryDirectory() as d:
        idx = Path(d, "share", "ament_index", "resource_index", "packages")
        idx.mkdir(parents=True)
        (idx / "turtlebot3_manipulation_description").touch()
        (Path(d, "share") / "turtlebot3_manipulation_description").symlink_to(XACRO.parents[1])
        os.environ["AMENT_PREFIX_PATH"] = d + os.pathsep + os.environ.get("AMENT_PREFIX_PATH", "")
        import xacro
        return xacro.process_file(str(XACRO)).toxml()


def chain(urdf_xml, child="camera_link", root="base_link"):
    """Joints from root to child, in order."""
    joints = {j.find("child").get("link"): j for j in ET.fromstring(urdf_xml).findall("joint")}
    out, link = [], child
    while link != root:
        j = joints[link]
        out.append(j)
        link = j.find("parent").get("link")
    return out[::-1]


def fk(joints, q):
    """base_link -> last child, q = dict joint name -> rad."""
    T = np.eye(4)
    for j in joints:
        o = j.find("origin")
        xyz = [float(v) for v in o.get("xyz", "0 0 0").split()] if o is not None else [0, 0, 0]
        rpy = [float(v) for v in o.get("rpy", "0 0 0").split()] if o is not None else [0, 0, 0]
        T = T @ tf(rpy_matrix(*rpy), xyz)
        if j.get("type") in ("revolute", "continuous"):
            T = T @ tf(axis_angle([float(v) for v in j.find("axis").get("xyz").split()], q[j.get("name")]))
    return T


def camera_link_to_color_optical(nominal=False):
    """camera_link (x fwd, y left, z up) -> camera_color_optical_frame (x right, y down, z fwd)."""
    R, t = (NOMINAL_R, NOMINAL_T) if nominal else (DEPTH_TO_COLOR_R, DEPTH_TO_COLOR_T)
    link_to_depth_opt = tf(rpy_matrix(-np.pi / 2, 0, -np.pi / 2))
    depth_opt_to_color_opt = np.linalg.inv(tf(R, t))  # color frame expressed in depth optical coordinates
    return link_to_depth_opt @ depth_opt_to_color_opt


def read_arm_joints():
    """URDF joint angles (rad) of joint1..4 read over the OpenCR usb_to_dxl bridge (protocol 2.0, 1 Mbps)."""
    import serial

    def crc(d):
        c = 0
        for b in d:
            c ^= b << 8
            for _ in range(8):
                c = ((c << 1) ^ 0x8005) if c & 0x8000 else c << 1
                c &= 0xFFFF
        return c

    s = serial.Serial(sorted(glob.glob("/dev/ttyACM*"))[0], 1000000, timeout=0.1)
    ticks = []
    for i in ARM_IDS:
        body = bytes([0xFF, 0xFF, 0xFD, 0, i]) + struct.pack("<HB", 7, 2) + struct.pack("<HH", 132, 4)
        s.reset_input_buffer()
        s.write(body + struct.pack("<H", crc(body)))
        time.sleep(0.02)
        r = s.read(15)
        if len(r) < 13:
            raise RuntimeError(f"no reply from ID {i}")
        ticks.append(int.from_bytes(r[9:13], "little", signed=True))
    return (np.array(ticks) - 2048) * 2 * np.pi / 4096 - JOINT_OFFSETS, ticks


class CameraPose:
    """T_base_color for given joint angles; .to_base(points Nx3 in camera_color_optical_frame)."""

    def __init__(self, nominal=False):
        self.joints = chain(render_urdf())
        self.link_to_color = camera_link_to_color_optical(nominal)

    def T(self, q4):
        return fk(self.joints, dict(zip(["joint1", "joint2", "joint3", "joint4"], q4))) @ self.link_to_color

    def to_base(self, q4, pts):
        T = self.T(q4)
        return np.asarray(pts, float) @ T[:3, :3].T + T[:3, 3]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--joints", nargs=4, type=float, metavar=("J1", "J2", "J3", "J4"), help="URDF rad; default: read the arm")
    ap.add_argument("--nominal", action="store_true", help="catalog color offset (15 mm) instead of factory extrinsics")
    ap.add_argument("--point", nargs=3, type=float, metavar=("X", "Y", "Z"), help="camera optical point (m) to convert")
    add_robot_argument(ap)
    a = ap.parse_args()
    set_robot(a.robot)
    if a.joints:
        q = np.array(a.joints)
    else:
        q, ticks = read_arm_joints()
        print("ticks", ticks)
    print("joints (URDF rad)", np.round(q, 3).tolist())
    cp = CameraPose(a.nominal)
    T = cp.T(q)
    z = T[:3, 2]  # optical axis in base_link
    print("camera_color_optical_frame in base_link:")
    print("  position (m)   ", np.round(T[:3, 3], 4).tolist())
    print("  optical axis   ", np.round(z, 3).tolist(), f"(pitch down {np.degrees(np.arcsin(-z[2])):.1f} deg)")
    print("  T =\n" + np.array2string(T, precision=4, suppress_small=True))
    if z[2] < 0:
        t = -T[2, 3] / z[2]
        print("  optical axis hits z=0 (base_link plane) at", np.round(T[:3, 3] + t * z, 3).tolist())
    if a.point:
        print("point in base_link", np.round(cp.to_base(q, [a.point])[0], 4).tolist())
    sys.stdout.flush()


if __name__ == "__main__":
    main()
