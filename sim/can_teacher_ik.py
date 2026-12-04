"""IK teacher for sim/can_teacher.py (no Isaac imports, unit-tested in tests/test_can_teacher_ik.py).

Planar OpenMANIPULATOR-X model from the URDF: joint1 axis at x = -0.080 m in base_footprint, joint2 0.1775 m above the
floor, upper arm (0.024, 0.128), forearm 0.124, tool length TOOL from joint4 to the point between the finger pads.
Pitch is the tool angle below horizontal (q2 + q3 + q4).
"""
import math

import numpy as np

JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
REAL_OBS_POSE = np.array([0.0, -0.446, -1.072, 1.985])  # measured observation pose, URDF rad, joint4 offset -42 deg applied
# With the URDF camera mount the real joint values look ~41 deg too shallow (unresolved calibration, see the experiment
# report). The sim start pose is the URDF pose closest to the measured view: optical axis 53.3 deg down at 0.446 m
# (measured: 56.7 deg, 0.481 m); the residual is covered by the start-pose noise below.
OBS_POSE = np.array([0.0, -0.18, -0.74, 1.33])
# The observation pose looks 0.3-0.6 m ahead, beyond arm reach (the can would sit under the jaw at the image bottom).
# After the chassis has approached, the pick starts from this pose instead: optical axis 71 deg down from 0.32 m,
# centred on the reachable floor (x ~ 0.19 m, i.e. 0.27 m from the joint1 axis). Sim-defined; check on the robot.
PICK_VIEW_POSE = np.array([0.0, -0.52, 0.46, 0.78])
GRIP_OPEN, GRIP_CLOSED = 0.019, -0.010              # gripper_left_joint limits (m)
LIMITS = np.array([[-1.52, 1.52], [-1.79, 1.57], [-1.08, 1.571], [-0.567, 2.083]])  # robot:=team arm_limits (URDF xacro)
# link5 -> camera_color_optical_frame from the URDF (tools/camera_pose.py chain, factory depth->colour extrinsics)
L5_CAM = np.array([[0.00024, -0.49724, 0.86762, 0.04786], [-0.99996, -0.00811, -0.00437, 0.03227],
                   [0.00921, -0.86758, -0.49722, 0.06362], [0.0, 0.0, 0.0, 1.0]])
FX, CX, CY, W, H = 607.3, 329.0, 249.2, 640, 480
CAN_R, CAN_H = 0.0265, 0.134
# Planar arm (URDF): joint1 axis at x = -0.080 m in base_footprint, joint2 at 0.1775 m above the floor.
J1_X, SHOULDER_Z = -0.080, 0.1775
UPPER, UPPER_ANGLE, FOREARM = math.hypot(.024, .128), math.atan2(.128, .024), .124
TOOL = 0.112                                         # joint4 -> point between the finger pads (m)


def ik(r, z, pitch):
    """TCP at horizontal distance r from the joint1 axis and height z above the floor, tool pitch (down +).
    Returns (q2, q3, q4) and the law-of-cosines value (|c| > 1: out of reach)."""
    wr, wz = r - TOOL * math.cos(pitch), z + TOOL * math.sin(pitch) - SHOULDER_Z
    c = (wr * wr + wz * wz - UPPER ** 2 - FOREARM ** 2) / (2 * UPPER * FOREARM)
    elbow = -math.acos(max(-1., min(1., c)))
    upper = math.atan2(wz, wr) - math.atan2(FOREARM * math.sin(elbow), UPPER + FOREARM * math.cos(elbow))
    q2 = UPPER_ANGLE - upper
    q3 = -upper - elbow - q2
    return np.array([q2, q3, pitch - q2 - q3]), c


def fk(q2, q3, q4):
    """(r, z, pitch) of the TCP, same convention as ik()."""
    p = q2 + q3 + q4
    r = .024 * math.cos(q2) + .128 * math.sin(q2) + .124 * math.cos(q2 + q3) + TOOL * math.cos(p)
    z = SHOULDER_Z - .024 * math.sin(q2) + .128 * math.cos(q2) - .124 * math.sin(q2 + q3) - TOOL * math.sin(p)
    return r, z, p


def smooth(t):
    t = min(max(t, 0.), 1.)
    return t * t * (3 - 2 * t)


class Teacher:
    """Waypoints in (yaw, r, z, pitch, grip); the arm follows straight lines in that space with IK at every step."""

    PHASES = [('reach', 1.8), ('approach', 1.0), ('close', 0.7), ('lift', 1.0), ('hold', 0.5)]

    def __init__(self, start_q, can_xy, rng):
        self.start_q = start_q.copy()
        dx, dy = can_xy[0] - J1_X, can_xy[1]
        self.yaw = math.atan2(dy, dx)
        self.r_can = math.hypot(dx, dy)
        self.z_grasp = rng.uniform(.075, .100)
        self.pitch = rng.uniform(.45, .72)
        r0, z0, p0 = fk(*start_q[1:4])
        self.waypoints = [
            (start_q[0], r0, z0, p0, GRIP_CLOSED),
            (self.yaw, self.r_can - .070, self.z_grasp + .045, self.pitch, GRIP_OPEN),
            (self.yaw, self.r_can + .004, self.z_grasp, self.pitch, GRIP_OPEN),
            (self.yaw, self.r_can + .004, self.z_grasp, self.pitch, GRIP_CLOSED),
            (self.yaw, self.r_can - .030, self.z_grasp + .090, self.pitch, GRIP_CLOSED),
            (self.yaw, self.r_can - .030, self.z_grasp + .090, self.pitch, GRIP_CLOSED)]
        self.duration = sum(d for _, d in self.PHASES)
        self.worst_cos = 0.

    def target(self, t):
        """Joint targets (5,) at time t."""
        start = 0.
        for k, (_, d) in enumerate(self.PHASES):
            if t < start + d or k == len(self.PHASES) - 1:
                s = smooth((t - start) / d)
                a, b = np.array(self.waypoints[k]), np.array(self.waypoints[k + 1])
                yaw, r, z, pitch, grip = a + (b - a) * s
                if k == 0:  # gripper opens in the second half of the reach only
                    grip = GRIP_CLOSED + (GRIP_OPEN - GRIP_CLOSED) * smooth((t - start) / d * 2 - 1)
                break
            start += d
        arm, c = ik(r, z, pitch)
        self.worst_cos = max(self.worst_cos, abs(c))
        q = np.concatenate([[yaw], arm])
        q = np.clip(q, LIMITS[:, 0], LIMITS[:, 1])
        return np.concatenate([q, [grip]])


