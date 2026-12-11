"""Planar OpenMANIPULATOR-X IK and pick/place waypoint planning (no ROS imports, unit-tested).

Copied unchanged from logicat_executor/logicat_executor/arm_ik.py (the IK executor moves into control, plan 6-1).
ik()/fk(), the joint limits and PICK_VIEW_POSE are copied from sim/can_teacher_ik.py (2026-12-07, 5af87fb).
Frame: base_link x forward, y left; heights are above the floor. joint1 axis at x = J1_X, joint2 SHOULDER_Z above
the floor. Pitch is the tool angle below horizontal (q2 + q3 + q4).
A waypoint is (yaw, r, z, pitch): joint1 angle, TCP distance from the joint1 axis, TCP height, tool pitch.
"""
import math

import numpy as np

ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4']
GRIPPER_JOINT = 'gripper_left_joint'
PICK_VIEW_POSE = np.array([0.0, -0.52, 0.46, 0.78])  # sim-defined, check on the robot
# Joint limits: the range robot:=team and robot:=mine share (turtlebot3_manipulation.urdf.xacro arm_limits, 07e77e4),
# so a plan fits either robot's controller. team [[-1.52, 1.52], [-1.79, 1.57], [-1.08, pi/2], [-0.567, 2.083]];
# mine [[-0.9 pi, 0.9 pi], [-0.68 pi, pi/2], [-1.08, pi/2], [-1.30 (wrist D435) or -0.57 pi, 0.65 pi = 2.0420]].
# Upper bounds rounded inwards (pi/2 -> 1.5707, 0.65 pi -> 2.042).
LIMITS = np.array([[-1.52, 1.52], [-1.79, 1.57], [-1.08, 1.5707], [-0.567, 2.042]])  # team ∩ mine
GRIP_MIN, GRIP_MAX = -0.010, 0.0225                 # gripper_left_joint command range (ros2_control xacro, 12-11)
J1_X, SHOULDER_Z = -0.080, 0.1775
UPPER, UPPER_ANGLE, FOREARM = math.hypot(.024, .128), math.atan2(.128, .024), .124
TOOL = 0.112                                         # joint4 -> point between the finger pads (m)

# Pitches tried in order for a pick (teacher range 0.45-0.72 first, then steeper/shallower).
PICK_PITCHES = (0.60, 0.72, 0.45, 0.90, 1.10, 0.30, 1.30)
PLACE_PITCHES = (0.0, 0.3, 0.6, -0.2, 0.9)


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


def joints(wp):
    """Joint angles (4,) for waypoint (yaw, r, z, pitch), or None when out of reach or outside the limits."""
    yaw, r, z, pitch = wp
    arm, c = ik(r, z, pitch)
    if abs(c) > 1.0:
        return None
    q = np.concatenate([[yaw], arm])
    if np.any(q < LIMITS[:, 0]) or np.any(q > LIMITS[:, 1]):
        return None
    return q


def polar(x, y):
    """(yaw, r) of a base_link floor point seen from the joint1 axis."""
    dx = x - J1_X
    return math.atan2(y, dx), math.hypot(dx, y)


def line(a, b, steps):
    """Joint configurations along the straight line a -> b in (yaw, r, z, pitch), b included; None if any fails."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    out = []
    for k in range(1, steps + 1):
        q = joints(a + (b - a) * (k / steps))
        if q is None:
            return None
        out.append(q)
    return out


def plan_pick(x, y, grasp_z, pre_back=0.070, pre_up=0.045, lift_back=0.030, lift_up=0.090, steps=8):
    """Waypoints for a pick at base_link (x, y), grasp height grasp_z above the floor.
    Returns dict(pitch, pre, grasp, lift, down, up) with down/up lists of joint configurations, or None (F20)."""
    yaw, r = polar(x, y)
    for pitch in PICK_PITCHES:
        pre = (yaw, r - pre_back, grasp_z + pre_up, pitch)
        grasp = (yaw, r + 0.004, grasp_z, pitch)
        lift = (yaw, r - lift_back, grasp_z + lift_up, pitch)
        if joints(pre) is None:
            continue
        down = line(pre, grasp, steps)
        up = line(grasp, lift, steps)
        if down is None or up is None:
            continue
        return {'pitch': pitch, 'pre': joints(pre), 'down': down, 'up': up, 'lift': up[-1]}
    return None


def plan_place(x, y, release_z, above=0.050, max_short=0.080, steps=8):
    """Waypoints to release at base_link (x, y), TCP height release_z. The release point may move up to max_short
    towards the robot when (x, y) itself is out of reach. Returns dict(pitch, short, above, down, up) or None (F30)."""
    yaw, r = polar(x, y)
    for short in np.arange(0.0, max_short + 1e-9, 0.01):
        rr = r - short
        for pitch in PLACE_PITCHES:
            hi = (yaw, rr, release_z + above, pitch)
            lo = (yaw, rr, release_z, pitch)
            if joints(hi) is None:
                continue
            down = line(hi, lo, steps)
            if down is None:
                continue
            return {'pitch': pitch, 'short': float(short), 'above': joints(hi), 'down': down,
                    'up': list(reversed(down[:-1])) + [joints(hi)]}
    return None
