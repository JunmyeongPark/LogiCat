#!/usr/bin/env python3
"""Whole-mission check of the real mission_node on a virtual maze (docs/mission-flow.md).

Starts mission_node (config/mission.yaml + scenario overrides) and robot_state_publisher (real URDF, robot:=mine as on pa01),
and plays everything around them, so no ros2_control is needed (2026-12-09: no Nav2 either):
  - map -> odom -> base_footprint TF and /odom (the robot pose), /map (saved map: walls, boxes, bins)
  - /scan_filtered (ray cast on what is there now: walls, bins, the boxes standing now (not the boxes of the map that
    are gone), the box that appears while driving; the rear +-19 deg is blind)
  Boxes move (2026-12-11 rules): the map is made once; boxes of the map may be gone (--boxes-gone, --box-vanish),
  boxes may stand where the map has none (--boxes-new, --box-appear), 0-5 of them (--boxes).
  - /cmd_vel (what reaches the wheels after the collision monitor)
  - arm / gripper FollowJointTrajectory servers and /joint_states, controller_manager list/switch services
  - control in place of logicat_control's control_master: /track/goal -> /track/status (NORMAL with the APPROACH
    part, REVERSE, STRAIGHT, SPIN, STOP; the collision monitor holds the robot at the box: commanding, /cmd_vel zero)
    and /arm/goal -> /arm/status (POSE, PICK, PLACE, STOP)
  - /detect: objects and bin AprilTags projected with the real camera TF (colour 69 x 42 deg, closed-jaw corner
    hidden, walls hide), floor plane from the TF
Floor objects are not in /map (below the LiDAR); driving over one that was never recorded (not in the camera layer of
/planning_grid) is counted as a bump.

    python3 mission_flow_world.py --scenario normal|corridor|hidden|swap|dynamic|miss|all [--timeout 600]
    python3 mission_flow_world.py --scenario p3_random [--seed N] [--hold] [--why-tags]   (docs/sm-scenario-random.md)

p3_random: the team maze with 5 boxes, a can / bottle / carton (standing or lying) and the bin materials drawn from
the seed; the real arm settings (search sweeps at mission.yaml speed), picks assumed to succeed, places checked for
the right bin only. sim/view_mission.py shows it in Isaac Sim (same ROS_DOMAIN_ID).

Exits 0 when every scenario ends DONE with 3 placed and back home, 1 otherwise. Domain 88, localhost only.
"""
import argparse
import heapq
import json
import math
import os
import signal
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
from pathlib import Path

import rclpy
import yaml
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers, SwitchController
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from geometry_msgs.msg import TwistStamped
from logicat_interfaces.action import Detect, ExecutePick, ExecutePlace
from logicat_interfaces.msg import (ArmGoal, ArmStatus, Detection, FaultCode, HwState, MissionEvent, MissionState,
                                    TrackGoal, TrackStatus)
from nav2_msgs.action import FollowPath, Spin   # result / feedback shapes reused by the motion emulation
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

HERE = Path(__file__).resolve().parent
# Gripper (gripper_left_joint, m) as on the robot: command range -0.010 .. 0.0225 (ros2_control xacro), closed = lower
# limit, open = the IK executor's grip_open that real.launch.py gives (0.0215, above mission grip.open_threshold 0.020).
GRIP_OPEN, GRIP_CLOSED = 0.0215, -0.010
REPO = HERE.parents[1]
STATES = {0: 'WAIT', 1: 'SEARCH', 2: 'PATH_PLANNING', 3: 'PATH_TRACKING', 4: 'PICK', 5: 'PLACE', 6: 'FAULT', 7: 'DONE'}
BIN_OF = {'can': 'can', 'bottle': 'plastic', 'carton': 'paper'}
RES = 0.03
INSCRIBED = 0.158
FOOT = (-0.21, 0.10, 0.158)        # nav2.yaml footprint: x back, x front, half width
OBJ_R = 0.05
# logicat_control/config/control.yaml (the real robot's control_master): v_normal, w_spin, lateral rotate_w / w_max /
# ld, v_approach
SPEED, TURN = 0.20, 0.6            # m/s, rad/s (w_spin: turns on the spot)
ROTATE_W, W_MAX, LOOKAHEAD, V_APPROACH = 0.8, 1.5, 0.12, 0.04
HFOV, VFOV = math.radians(34.5), math.radians(21.0)
TAG_Z, TAG_RANGE = 0.083, 0.6     # AprilTag: front face centre height; read only from the front, this close

# ---- worlds (2.0 x 2.3 m maze, start bottom left, bins along the top wall) ---------------------------------------
# (material, tag id, x, y, yaw the robot faces to place [deg]); bins are 0.2 x 0.2 m unless the world says bin_size
BINS = [('can', 0, 0.45, 2.15, 90.0), ('plastic', 1, 1.0, 2.15, 90.0), ('paper', 2, 1.55, 2.15, 90.0)]
WORLDS = {
    'normal': dict(walls=[(0.0, 1.05, 1.35, 1.10), (0.80, 0.30, 1.005, 0.37), (0.30, 1.50, 0.37, 1.705)],
                   objects=[('can', 1.40, 0.55, 0.13), ('bottle', 1.75, 1.40, 0.18), ('carton', 0.80, 1.55, 0.12)],
                   route=[(1.10, 0.60, 0.0), (1.65, 0.90, 90.0), (1.00, 1.55, 90.0)]),
    'corridor': dict(walls=[(0.0, 1.05, 1.50, 1.10), (1.95, 1.05, 2.0, 1.10), (0.80, 0.30, 1.005, 0.37)],
                     objects=[('can', 1.30, 0.55, 0.13), ('carton', 1.725, 1.075, 0.12), ('bottle', 0.60, 1.70, 0.18)],
                     route=[(1.30, 0.75, 90.0), (1.72, 0.70, 90.0), (1.72, 1.45, 90.0), (1.00, 1.70, 90.0)]),
    'hidden': dict(walls=[(0.0, 1.05, 1.35, 1.10), (0.80, 0.0, 0.85, 0.55), (0.05, 0.55, 0.255, 0.62)],
                   objects=[('can', 1.40, 0.45, 0.13), ('carton', 1.70, 1.50, 0.12), ('bottle', 0.25, 0.30, 0.18)],
                   route=[(1.10, 0.60, 0.0), (1.65, 0.90, 90.0), (1.00, 1.55, 90.0)], start=(1.20, 0.25, 90.0)),
    'swap': dict(walls=[(0.0, 1.05, 1.50, 1.10), (1.95, 1.05, 2.0, 1.10), (0.80, 0.30, 1.005, 0.37)],
                 objects=[('can', 0.70, 0.75, 0.13), ('bottle', 1.25, 0.80, 0.18), ('carton', 1.725, 1.075, 0.12)],
                 route=[(0.75, 0.50, 0.0), (1.40, 0.55, 34.0), (1.72, 1.45, 90.0), (1.00, 1.70, 90.0)],
                 start=(0.30, 0.30, 17.0)),
}
# The scanned arena (sim/assets/arena_clean/layout.yaml, maps/arena_clean) shifted by ARENA_OFFSET into this grid:
# outer fence 1.888 x 2.2 m, two wall stubs, bins along the north fence, two standing 20.5 x 7 cm boxes.
ARENA_OFFSET = (1.30, 1.68)


def _arena():
    ox, oy = ARENA_OFFSET
    seg = [((-1.225, -1.605), (0.663, -1.605)), ((0.663, -1.605), (0.663, 0.595)), ((0.663, 0.595), (-1.225, 0.595)),
           ((-1.225, 0.595), (-1.225, -1.605)), ((-1.225, -0.865), (-0.81, -0.865)), ((0.663, -0.115), (0.227, -0.115))]
    walls = [(min(a[0], b[0]) + ox - 0.015, min(a[1], b[1]) + oy - 0.015, max(a[0], b[0]) + ox + 0.015,
              max(a[1], b[1]) + oy + 0.015) for a, b in seg]
    boxes = [(1.05 - 0.1025, 0.93 - 0.035, 1.05 + 0.1025, 0.93 + 0.035), (0.65 - 0.035, 1.73 - 0.1025, 0.65 + 0.035, 1.73 + 0.1025)]
    return dict(walls=walls + boxes, boxes=boxes, arena=True,
                bins=[('can', 0, 0.45, 2.10, 90.0), ('plastic', 1, 1.00, 2.10, 90.0), ('paper', 2, 1.55, 2.10, 90.0)],
                objects=[('can', 1.60, 0.48, 0.13), ('bottle', 0.70, 1.28, 0.18), ('carton', 1.70, 1.73, 0.12)],
                route=[(1.00, 0.45, 30.0), (1.20, 1.25, 90.0), (1.00, 1.65, 90.0)], start=(0.35, 0.33, 0.0))


WORLDS['arena'] = _arena()

# Project 3 maze drawn from the plan (branch claude/map-239457, sim/assets/arena_p3/layout.yaml, maps/arena_p3):
# 2.25 x 1.9 m, stubs I1 (south) and I2 (north), bins on the east wall with the opening to the west, the three
# pickup spots of the plan for the objects, two standing 20.5 x 7 cm boxes. Same frame as the layout (offset 0).
P3_DIR = REPO / 'sim/assets/arena_p3'


def place_boxes(walls, size, keep_clear, reach, start, n, seed, box=(0.205, 0.07), clear=INSCRIBED + 0.02, near=0.24):
    """n standing boxes (footprint `box` = long x short side, default 20.5 x 7 cm) at random (fixed seed): off walls,
    keep_clear points and each other, and only where the robot (a disc of radius `clear`, default inscribed radius
    + 2 cm) can still get from the start to within `near` of every point of `reach`."""
    import random
    rng = random.Random(seed)
    nx, ny = int(math.ceil(size[0] / RES)), int(math.ceil(size[1] / RES))

    def connected(rects):
        r = clear
        n_ = int(math.ceil(r / RES))
        blocked = bytearray(nx * ny)
        for cy in range(ny):
            for cx in range(nx):
                x, y = (cx + 0.5) * RES, (cy + 0.5) * RES
                if cx in (0, nx - 1) or cy in (0, ny - 1) or any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in rects):
                    for ddy in range(-n_, n_ + 1):
                        for ddx in range(-n_, n_ + 1):
                            ax, ay = cx + ddx, cy + ddy
                            if 0 <= ax < nx and 0 <= ay < ny and math.hypot(ddx, ddy) * RES <= r:
                                blocked[ay * nx + ax] = 1
        s0 = (int(start[0] // RES), int(start[1] // RES))
        seen, todo = {s0}, [s0]
        while todo:
            cx, cy = todo.pop()
            for ddx, ddy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                c = (cx + ddx, cy + ddy)
                if 0 <= c[0] < nx and 0 <= c[1] < ny and c not in seen and not blocked[c[1] * nx + c[0]]:
                    seen.add(c)
                    todo.append(c)
        k = int(near / RES)
        return all(any((int((px + ddx * RES) // RES), int((py + ddy * RES) // RES)) in seen
                       for ddx in range(-k, k + 1) for ddy in range(-k, k + 1))
                   for px, py in reach)
    boxes = []
    for _ in range(2000):
        if len(boxes) == n:
            break
        cx, cy = rng.uniform(0.25, size[0] - 0.35), rng.uniform(0.25, size[1] - 0.25)
        hx, hy = (box[0] / 2, box[1] / 2) if rng.random() < 0.5 else (box[1] / 2, box[0] / 2)
        b = (cx - hx, cy - hy, cx + hx, cy + hy)

        def gap(r, x, y):   # distance from a point to a rectangle
            return math.hypot(max(r[0] - x, 0, x - r[2]), max(r[1] - y, 0, y - r[3]))
        if any(gap(b, px, py) < d for px, py, d in keep_clear):
            continue
        if any(not (b[2] + 0.05 < w[0] or w[2] + 0.05 < b[0] or b[3] + 0.05 < w[1] or w[3] + 0.05 < b[1])
               for w in walls + boxes):
            continue
        if connected(walls + boxes + [b]):
            boxes.append(b)
    return boxes


def _p3(seed, objects=None, box=(0.205, 0.07), box_h=0.205, tags=(0, 1, 2), materials=('can', 'plastic', 'paper'),
        clear=INSCRIBED + 0.02, near=0.24, check=0.40, nbox=5):
    seg = [((0.075, 0.05), (2.325, 0.05)), ((2.325, 0.05), (2.325, 1.95)), ((2.325, 1.95), (0.075, 1.95)),
           ((0.075, 1.95), (0.075, 0.05)), ((1.575, 0.05), (1.575, 0.45)), ((0.825, 1.95), (0.825, 1.55))]
    walls = [(min(a[0], b[0]) - 0.015, min(a[1], b[1]) - 0.015, max(a[0], b[0]) + 0.015, max(a[1], b[1]) + 0.015)
             for a, b in seg]
    bins = [(m, t, 2.217, y, 0.0) for m, t, y in zip(materials, tags, (0.50, 1.00, 1.50))]   # east wall, opening west
    objects = objects or [('can', 0.80, 0.95, 0.13), ('bottle', 1.15, 1.43, 0.18), ('carton', 1.35, 0.79, 0.12)]
    route = [(1.05, 0.62, 30.0), (1.30, 1.15, 0.0), (1.72, 1.00, 0.0)]
    start = (0.55, 0.55, 0.0)
    fronts = [(b[2] - check, b[3]) for b in bins] + [(b[2] - 0.25, b[3]) for b in bins]   # tag reading, placing
    keep = ([(o[1], o[2], 0.30) for o in objects] + [(x, y, 0.30) for x, y in fronts] +
            [(b[2], b[3], 0.35) for b in bins] + [(start[0], start[1], 0.40)] + [(r[0], r[1], 0.30) for r in route])
    boxes = place_boxes(walls, (2.45, 2.05), keep, [(o[1], o[2]) for o in objects] + fronts, start, nbox, seed, box,
                        clear, near)
    return dict(walls=walls + boxes, boxes=boxes, box_h=box_h, size=(2.45, 2.05), arena_usd=str(P3_DIR / 'arena_p3.usda'),
                draw_bins=False, bin_size=(0.196, 0.246), bins=bins, objects=objects, route=route, start=start)


WORLDS['p3'] = _p3('p3')
WORLDS['p3_dynamic'] = dict(_p3('p3_dynamic'), dynamic='ahead')   # a box appears across the path while driving (K14)
WORLDS['p3_miss'] = dict(_p3('p3_miss'), miss=True)              # the first grasp of each object misses (C8)
WORLDS['p3_miss_all'] = dict(_p3('p3_miss_all'), miss='all', expect_placed=2)      # every grasp of the can misses: C9, on (issue #29)
# the bottle in the north-west corner behind I2: not seen from the start or the route, found by exploring (E1)
WORLDS['p3_hidden'] = _p3('p3_hidden', [('can', 0.80, 0.95, 0.13), ('bottle', 0.35, 1.75, 0.18),
                                         ('carton', 1.35, 0.79, 0.12)])
WORLDS['dynamic'] = dict(WORLDS['normal'], dynamic=(1.30, 0.72, 1.505, 0.79, 1.2))  # box appears on the 2nd drive, 0.3 s in
WORLDS['miss'] = dict(WORLDS['normal'], miss=True)

# ---- p3_random: state machine flow on a random layout of the team maze (docs/sm-scenario-random.md) --------------
# Boxes 21 x 21 x 7 cm standing on a 21 x 7 face (footprint 0.21 x 0.07 m, 0.21 m tall: the LiDAR sees them),
# one can / bottle / milk carton each, standing or lying, the bins' AprilTags 30 / 31 / 32 (mission-flow.md).
# Object sizes from the prop USDs in sim/assets: standing height, lying height (thickness) [m].
OBJ_SIZE = {'can': (0.133, 0.054), 'bottle': (0.170, 0.053), 'carton': (0.115, 0.036)}
TAG_OF = {'can': 30, 'plastic': 31, 'paper': 32}   # bin AprilTag (tag36h11) id per material
POSTURE_STANDING, POSTURE_LYING = 1, 2   # FloorObject.POSTURE_*
TURN_R = math.hypot(FOOT[0], FOOT[2])    # 0.263 m: the footprint turning on the spot (circumscribed radius)
BIN_CHECK = float(yaml.safe_load((REPO / 'logicat_mission/config/mission.yaml').read_text())['planning_master'][
    'ros__parameters']['target_planner']['bin_check_distance'])   # tag reading spot in front of a bin (kept clear)


def _p3_random(seed, nbox=5, gone=0, new=0):
    """Objects first (off walls, bins and their fronts, the start and the viewpoints, apart), then the boxes kept
    0.30 m off them and placed only where the robot can still reach every object and bin front from the start.
    The same seed gives the same layout; a layout that cannot take the boxes is drawn again.
    Boxes move (2026-12-11 rules): `nbox` boxes in the map, `gone` of them not there when the mission starts, `new`
    more standing where the map has none (nbox - gone + new <= 5, all of them together still leave every place
    reachable)."""
    if not (0 <= gone <= nbox and nbox - gone + new <= 5 and nbox + new <= 8):
        raise ValueError(f'boxes: {nbox} in the map, {gone} gone, {new} new: 0-5 standing, gone <= in the map')
    import random
    rng = random.Random(seed)
    materials = ['can', 'plastic', 'paper']
    rng.shuffle(materials)            # bin slots south -> north; only their AprilTags tell them apart
    kw = dict(box=(0.21, 0.07), box_h=0.21, tags=tuple(TAG_OF[m] for m in materials), materials=tuple(materials),
              clear=TURN_R + 0.02, near=0.35, check=BIN_CHECK, nbox=nbox + new)
    base = _p3(f'p3_random_{seed}_probe', **kw)   # walls, bins, route
    walls = base['walls'][:6]
    bins, route, start = base['bins'], base['route'], base['start']
    fronts = [(b[2] - BIN_CHECK, b[3]) for b in bins] + [(b[2] - 0.25, b[3]) for b in bins]

    def gap(r, x, y):
        return math.hypot(max(r[0] - x, 0, x - r[2]), max(r[1] - y, 0, y - r[3]))
    for attempt in range(50):
        objects = []
        for cls in ('can', 'bottle', 'carton'):
            for _ in range(5000):
                x, y = rng.uniform(0.25, 2.15), rng.uniform(0.25, 1.75)
                if (any(gap(w, x, y) < 0.20 for w in walls) or any(math.hypot(x - b[2], y - b[3]) < 0.35 for b in bins)
                        or any(math.hypot(x - fx, y - fy) < 0.30 for fx, fy in fronts)
                        or math.hypot(x - start[0], y - start[1]) < 0.40
                        or any(math.hypot(x - r[0], y - r[1]) < 0.25 for r in route)
                        or any(math.hypot(x - o[1], y - o[2]) < 0.30 for o in objects)):
                    continue
                lying = rng.random() < 0.5
                h = OBJ_SIZE[cls][1 if lying else 0]
                objects.append((cls, round(x, 3), round(y, 3), h, POSTURE_LYING if lying else POSTURE_STANDING,
                                round(rng.uniform(0.0, 180.0), 1) if lying else 0.0))
                break
        spec = _p3(f'p3_random_{seed}_{attempt}', objects, **kw)
        if len(objects) == 3 and len(spec['boxes']) == nbox + new:
            placed = spec['boxes']
            in_map, extra = placed[:nbox], placed[nbox:]
            spec = dict(spec, walls=walls + in_map, boxes=in_map, real_boxes=in_map[gone:] + extra)
            return dict(spec, real_arm=True, assume_grasp=True, seed=seed)
    raise RuntimeError(f'seed {seed}: no layout with 3 objects and {nbox + new} boxes')


def yaw_msg(yaw):
    return SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def yaw_q(yaw):
    return (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def q_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rot(q, v, inverse=False):
    w, x, y, z = q.w, (-q.x if inverse else q.x), (-q.y if inverse else q.y), (-q.z if inverse else q.z)
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx))


class World(Node):
    def __init__(self, name, spec):
        super().__init__('mission_flow_world')
        self.name, self.spec = name, spec
        self.lock = threading.RLock()
        sx, sy, syaw = spec.get('start', (0.30, 0.30, 0.0))
        self.pose = [sx, sy, math.radians(syaw)]
        self.twist = (0.0, 0.0)
        self.objects = {f'o{i}': dict(cls=o[0], x=o[1], y=o[2], h=o[3], posture=o[4] if len(o) > 4 else 0,
                                      yaw=math.radians(o[5]) if len(o) > 5 else 0.0, state='floor')
                        for i, o in enumerate(spec['objects'])}
        map_boxes = [tuple(b) for b in spec.get('boxes', [])]
        self.fixed = [w for w in spec['walls'] if tuple(w) not in map_boxes]   # fence, inner walls
        self.map_boxes = map_boxes                                           # boxes in /map
        self.real_boxes = [tuple(b) for b in spec.get('real_boxes', map_boxes)]   # boxes standing now
        self.walls = self.fixed + self.real_boxes
        self.box_holds = 0               # drive steps held at a box (the collision monitor; a box nobody avoided)
        self.vanished = None             # the map box taken away during the mission (--box-vanish)
        self.dynamic = None              # (x0, y0, x1, y1) once the box has appeared (LiDAR sees it, map does not)
        self.held, self.bumped, self.missed = None, set(), set()
        self.arm_out = 0                 # drive steps with the arm off its travel pose (issue #29)
        self.grid = None                 # last /planning_grid (camera layer = recorded floor objects)
        self.track_job = None            # TrackGoal being played (control's part)
        self.arm_job = None              # ArmGoal being played
        drive = yaml.safe_load((REPO / 'logicat_mission/config/mission.yaml').read_text())[
            'planning_master']['ros__parameters']['arm']['drive_pose']   # where the real arm is after bringup
        self.joints = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), map(float, drive)), gripper_left_joint=GRIP_CLOSED)
        self.follow_goal = 0
        self.drives = 0
        self.motion = 'idle'   # WORLD_DEBUG: what moves the robot now
        self.events, self.actions, self.mission, self.hw = [], [], None, None
        self.virtual = None              # --external: last /virtual_detect/world
        cb = ReentrantCallbackGroup()
        w, h = spec.get('size', (2.0, 2.3))
        self.nx, self.ny = int(math.ceil(w / RES)), int(math.ceil(h / RES))
        self.bins = spec.get('bins', BINS)
        self.static_occ = self.rasterize(self.walls, bins=True)       # what is there (LiDAR, bumps)
        self.map_occ = (self.static_occ if self.real_boxes == self.map_boxes else
                        self.rasterize(self.fixed + self.map_boxes, bins=True))   # what the map says (never changes)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 50)
        self.tf_static_pub = self.create_publisher(TFMessage, '/tf_static', latched)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.cmd_nav = self.create_publisher(__import__('geometry_msgs.msg', fromlist=['TwistStamped']).TwistStamped,
                                             '/cmd_vel_nav', 10)
        self.cmd_out = self.create_publisher(__import__('geometry_msgs.msg', fromlist=['TwistStamped']).TwistStamped,
                                             '/cmd_vel', 10)
        self.create_timer(0.05, self.publish_state)
        self.world_pub = self.create_publisher(String, '/world/objects', 10)   # for sim/view_mission.py
        self.create_timer(0.2, self.publish_world)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.publish_static()
        self.publish_map()

        # control's part (logicat_control control_master): TrackGoal / ArmGoal in, statuses out (plan 7)
        status_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.track_status_pub = self.create_publisher(TrackStatus, '/track/status', status_qos)
        self.arm_status_pub = self.create_publisher(ArmStatus, '/arm/status', status_qos)
        self.create_subscription(TrackGoal, '/track/goal', self.on_track_goal, 10, callback_group=cb)
        self.create_subscription(ArmGoal, '/arm/goal', self.on_arm_goal, 10, callback_group=cb)
        self.create_subscription(OccupancyGrid, '/planning_grid', lambda m: setattr(self, 'grid', m), latched,
                                 callback_group=cb)
        self.scan_pub = self.create_publisher(LaserScan, '/scan_filtered', 10)
        self.create_timer(0.1, self.publish_track_status)
        self.create_timer(0.2, self.publish_scan)
        self.create_timer(0.05, lambda: self.cmd_out.publish(self.twist_msg(*self.twist)))
        if spec.get('external'):   # --external: tools/dev/virtual_detect.py + manual_executor.py --auto serve these
            self.create_subscription(String, '/virtual_detect/world', self.on_virtual_world, latched, callback_group=cb)
        else:
            ActionServer(self, Detect, '/detect', self.detect, callback_group=cb,
                         cancel_callback=lambda g: CancelResponse.ACCEPT)
        for ctrl, names in (('arm_controller', ['joint1', 'joint2', 'joint3', 'joint4']),
                            ('gripper_controller', ['gripper_left_joint'])):
            ActionServer(self, FollowJointTrajectory, f'/{ctrl}/follow_joint_trajectory',
                         lambda gh, n=names: self.trajectory(gh, n), callback_group=cb,
                         cancel_callback=lambda g: CancelResponse.ACCEPT)
        self.create_service(ListControllers, '/controller_manager/list_controllers', self.list_controllers,
                            callback_group=cb)
        self.create_service(SwitchController, '/controller_manager/switch_controller',
                            lambda req, res: setattr(res, 'ok', True) or res, callback_group=cb)
        self.create_subscription(MissionEvent, '/mission/events', self.on_event, 50, callback_group=cb)
        self.create_subscription(MissionState, '/mission/state', lambda m: setattr(self, 'mission', m), latched,
                                 callback_group=cb)
        self.create_subscription(HwState, '/hw/state', lambda m: setattr(self, 'hw', m), latched, callback_group=cb)
        self.hw_start = self.create_client(Trigger, '/hw/start', callback_group=cb)

    def on_virtual_world(self, msg):
        """--external: mirror the object states of tools/dev/virtual_detect.py (same order as the world file)."""
        d = json.loads(msg.data)
        self.virtual = d
        with self.lock:
            for o, v in zip(self.objects.values(), d.get('objects', [])):
                o.update(state=v['state'], x=v['x'], y=v['y'])

    def write_virtual_world(self, path):
        names = {POSTURE_STANDING: 'standing', POSTURE_LYING: 'lying'}
        w = dict(objects=[dict(cls=o['cls'], x=o['x'], y=o['y'], h=o['h'], posture=names.get(o['posture'], 'standing'),
                               yaw=math.degrees(o['yaw'])) for o in self.objects.values()],
                 bins=[dict(tag=int(b[1]), x=b[2], y=b[3], yaw=b[4]) for b in self.bins])
        path.write_text(yaml.safe_dump(w))

    # ---- grid ------------------------------------------------------------------------------------------------
    def rasterize(self, walls, bins):
        occ = bytearray(self.nx * self.ny)
        for cy in range(self.ny):
            for cx in range(self.nx):
                x, y = (cx + 0.5) * RES, (cy + 0.5) * RES
                o = cx in (0, self.nx - 1) or cy in (0, self.ny - 1)
                o = o or any(x0 <= x <= x1 and y0 <= y <= y1 for x0, y0, x1, y1 in walls)
                o = o or (bins and any(self.in_bin(x, y, b) for b in self.bins))
                occ[cy * self.nx + cx] = o
        return occ

    def in_bin(self, x, y, b):
        sx, sy = self.spec.get('bin_size', (0.2, 0.2))   # depth along the facing direction, width across it
        c, s_ = math.cos(math.radians(b[4])), math.sin(math.radians(b[4]))
        f, l = c * (x - b[2]) + s_ * (y - b[3]), -s_ * (x - b[2]) + c * (y - b[3])
        return abs(f) <= sx / 2 and abs(l) <= sy / 2

    def tag_point(self, b):   # front face centre, toward the robot
        d = self.spec.get('bin_size', (0.2, 0.2))[0] / 2 + 0.002
        return b[2] - d * math.cos(math.radians(b[4])), b[3] - d * math.sin(math.radians(b[4]))

    def occupied(self, x, y, lidar=True):
        cx, cy = int(x // RES), int(y // RES)
        if cx < 0 or cy < 0 or cx >= self.nx or cy >= self.ny or self.static_occ[cy * self.nx + cx]:
            return True
        d = self.dynamic
        return bool(lidar and d and d[0] <= x <= d[2] and d[1] <= y <= d[3])

    def footprint_hits(self, x, y, yaw, objects=True, margin=0.0):
        c, s = math.cos(yaw), math.sin(yaw)
        fx = FOOT[0] - margin
        while fx <= FOOT[1] + margin + 1e-9:
            fy = -FOOT[2] - margin
            while fy <= FOOT[2] + margin + 1e-9:
                px, py = x + c * fx - s * fy, y + s * fx + c * fy
                if self.occupied(px, py):
                    return True
                if objects and any(math.hypot(ox - px, oy - py) < 0.07 for ox, oy in self.floor_obstacles):
                    return True
                fy += RES / 2
            fx += RES / 2
        return False

    def footprint_hit_info(self, x, y, yaw, objects=True):
        """WORLD_DEBUG: the first footprint point that footprint_hits would stop at, and what it hits."""
        c, s = math.cos(yaw), math.sin(yaw)
        fx = FOOT[0]
        while fx <= FOOT[1] + 1e-9:
            fy = -FOOT[2]
            while fy <= FOOT[2] + 1e-9:
                px, py = x + c * fx - s * fy, y + s * fx + c * fy
                if self.occupied(px, py):
                    return f'map cell at ({px:.2f}, {py:.2f}) (footprint {fx:+.2f}, {fy:+.2f})'
                near = [(ox, oy) for ox, oy in self.floor_obstacles if math.hypot(ox - px, oy - py) < 0.07]
                if objects and near:
                    held = self.objects.get(self.held) if self.held else None
                    tag = (' = the held object\'s old spot' if held and
                           math.hypot(near[0][0] - held.get('x0', held['x']), near[0][1] - held.get('y0', held['y'])) < 0.06
                           else '')
                    return (f'floor obstacle point ({near[0][0]:.2f}, {near[0][1]:.2f}){tag} '
                            f'(footprint {fx:+.2f}, {fy:+.2f})')
                fy += RES / 2
            fx += RES / 2
        return 'nothing'

    def publish_map(self):
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.info.resolution = RES
        m.info.width, m.info.height = self.nx, self.ny
        m.info.origin.orientation.w = 1.0
        m.data = [100 if v else 0 for v in self.map_occ]
        self.map_pub.publish(m)

    def grid_value(self, x, y):
        g = self.grid
        if g is None:
            return 0
        cx = int((x - g.info.origin.position.x) / g.info.resolution)
        cy = int((y - g.info.origin.position.y) / g.info.resolution)
        if cx < 0 or cy < 0 or cx >= g.info.width or cy >= g.info.height:
            return 0
        return g.data[cy * g.info.width + cx]

    @property
    def floor_obstacles(self):
        """Recorded floor objects: their centre is an obstacle cell of /planning_grid that the map does not have."""
        return [(o['x'], o['y']) for o in self.objects.values() if o['state'] == 'floor' and self.recorded(o)]

    # ---- control's part: TrackGoal / ArmGoal (plays control_master) ---------------------------------------------
    MODE_OF = {TrackGoal.NORMAL: TrackStatus.MODE_NORMAL, TrackGoal.REVERSE: TrackStatus.MODE_REVERSE,
               TrackGoal.STRAIGHT: TrackStatus.MODE_STRAIGHT, TrackGoal.SPIN: TrackStatus.MODE_SPIN}

    class Job:
        """Goal-handle stand-in for the old Nav2 / executor handlers: cancel flag, feedback, one end status."""

        def __init__(self, world, kind, gid, request, mode=0):
            self.world, self.kind, self.id, self.request, self.mode = world, kind, gid, request, mode
            self.cancel, self.ended, self.remaining, self.code, self.detail = False, False, 0.0, 0, ''

        @property
        def is_cancel_requested(self):
            return self.cancel

        def publish_feedback(self, fb):
            self.remaining = float(fb.tracking_feedback.remaining_path_length)

        def end(self, state):
            if not self.ended:
                self.ended = True
                self.world.job_ended(self, state)

        def succeed(self):
            self.end('ok')

        def abort(self):
            self.end('failed')

        def canceled(self):
            self.end('canceled')

        def inner(self):
            """Handle for the pick / place emulation: it reports through its result, not by ending the job."""
            job = self

            class Inner:
                request = job.request

                @property
                def is_cancel_requested(self):
                    return job.cancel

                def succeed(self):
                    pass
            return Inner()

    def job_ended(self, job, state):
        if job.kind == 'track':
            s = TrackStatus(id=job.id, mode=job.mode, error_code=job.code if state == 'failed' else 0, detail=job.detail)
            s.state = {'ok': TrackStatus.SUCCEEDED, 'failed': TrackStatus.FAILED, 'canceled': TrackStatus.CANCELED}[state]
            if state == 'failed' and not s.error_code:
                s.error_code = TrackStatus.ERROR_NO_PROGRESS
            self.twist = (0.0, 0.0)
            self.track_status_pub.publish(s)
        else:
            a = ArmStatus(id=job.id, holding=self.held is not None,
                          gripper_position=float(self.joints['gripper_left_joint']))
            a.state = {'ok': ArmStatus.SUCCEEDED, 'failed': ArmStatus.FAILED, 'canceled': ArmStatus.CANCELED}[state]
            if state == 'failed':
                a.fault = job.fault if getattr(job, 'fault', None) else FaultCode(code='F90', detail=job.detail)
            self.arm_status_pub.publish(a)

    def publish_track_status(self):
        j = self.track_job
        if j is not None and not j.ended:
            self.track_status_pub.publish(TrackStatus(id=j.id, state=TrackStatus.RUNNING, mode=j.mode,
                                                      remaining=j.remaining, commanding=True))

    def on_track_goal(self, g):
        old = self.track_job
        if old is not None and not old.ended:
            old.cancel = True              # ends CANCELED (replaced or stopped)
        self.follow_goal += 1
        if g.mode == TrackGoal.STOP:
            self.track_status_pub.publish(TrackStatus(id=g.id, state=TrackStatus.SUCCEEDED))
            return
        poses = g.path.poses
        if g.mode in (TrackGoal.NORMAL, TrackGoal.REVERSE) and not poses:
            self.track_status_pub.publish(TrackStatus(id=g.id, state=TrackStatus.FAILED,
                                                      error_code=TrackStatus.ERROR_INVALID_PATH, detail='empty path'))
            return
        req = SimpleNamespace(path=g.path, controller_id='Reverse' if g.mode == TrackGoal.REVERSE else 'FollowPath',
                              approach_distance=float(g.approach_distance))
        job = self.Job(self, 'track', g.id, req, self.MODE_OF.get(g.mode, 0))
        self.track_job = job

        def run():
            if old is not None:
                while not old.ended:       # the old handler stops within a step
                    time.sleep(0.01)
            if g.mode in (TrackGoal.NORMAL, TrackGoal.REVERSE):
                self.follow_path(job)
            elif g.mode == TrackGoal.STRAIGHT:
                job.request.speed = 0.10 if g.distance > 0 else 0.05
                self.straight(job, float(g.distance), None)
            elif g.mode == TrackGoal.SPIN:
                job.request.target_yaw = float(g.angle)
                self.spin(job)
            if not job.ended:
                job.abort()
        threading.Thread(target=run, daemon=True).start()

    def arm_pose(self, name):
        arm = yaml.safe_load((REPO / 'logicat_mission/config/mission.yaml').read_text())[
            'planning_master']['ros__parameters']['arm']
        return list(map(float, arm.get(f'{name}_pose', arm['drive_pose'])))

    def on_arm_goal(self, g):
        old = self.arm_job
        if old is not None and not old.ended:
            old.cancel = True
        if g.mode == ArmGoal.STOP:
            return
        job = self.Job(self, 'arm', g.id, None)
        self.arm_job = job

        def run():
            if old is not None:
                while not old.ended:
                    time.sleep(0.01)
            cancelled = lambda: job.cancel  # noqa: E731
            if g.mode == ArmGoal.POSE:
                q = self.arm_pose(g.pose_name)
                if not math.isnan(g.joint1):
                    q[0] = float(g.joint1)
                target = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
                with self.lock:
                    largest = max(abs(v - self.joints[n]) for n, v in target.items())
                speed = 0.6 if self.spec.get('real_arm') else 4.0
                ok = self.move_arm(target, max(0.3, largest / speed), cancelled)
                job.canceled() if not ok else job.succeed()
                return
            pose = SimpleNamespace(position=g.target.point, orientation=yaw_msg(g.yaw))
            if g.mode == ArmGoal.PICK:
                job.request = SimpleNamespace(object_pose=SimpleNamespace(pose=pose),
                                              grasp_height=g.object_height * (g.grasp_height_ratio or 0.7))
                res = self.execute_pick(job.inner())
            else:
                job.request = SimpleNamespace(place_pose=SimpleNamespace(pose=pose), bin_class=g.bin_class)
                res = self.execute_place(job.inner())
            if job.cancel:
                job.canceled()
            elif res.success:
                job.succeed()
            else:
                job.fault = res.fault
                job.abort()
        threading.Thread(target=run, daemon=True).start()

    # ---- robot state ----------------------------------------------------------------------------------------
    def publish_static(self):
        t = TransformStamped()   # the RealSense driver publishes this on the robot (catalog colour lens offset)
        t.header.frame_id = 'camera_link'
        t.child_frame_id = 'camera_color_optical_frame'
        t.transform.translation.y = 0.015
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = -0.5, 0.5, -0.5, 0.5
        self.tf_static_pub.publish(TFMessage(transforms=[t]))

    def publish_state(self):
        now = self.get_clock().now().to_msg()
        with self.lock:
            x, y, yaw = self.pose
            v, w = self.twist
            joints = dict(self.joints)
        a = TransformStamped()
        a.header.stamp, a.header.frame_id, a.child_frame_id = now, 'map', 'odom'
        a.transform.translation.x, a.transform.translation.y = x, y
        a.transform.rotation.x, a.transform.rotation.y, a.transform.rotation.z, a.transform.rotation.w = yaw_q(yaw)
        b = TransformStamped()
        b.header.stamp, b.header.frame_id, b.child_frame_id = now, 'odom', 'base_footprint'
        b.transform.rotation.w = 1.0
        self.tf_pub.publish(TFMessage(transforms=[a, b]))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, 'odom', 'base_footprint'
        o.pose.pose.orientation.w = 1.0
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        self.odom_pub.publish(o)
        js = JointState()
        js.header.stamp = now
        js.name = list(joints)
        js.position = [float(joints[k]) for k in js.name]
        js.velocity = [0.0] * len(js.name)
        self.js_pub.publish(js)

    def publish_world(self):
        with self.lock:
            msg = dict(scenario=self.name, arena=bool(self.spec.get('arena') or self.spec.get('arena_usd')),
                       offset=list(ARENA_OFFSET) if self.spec.get('arena') else [0.0, 0.0],
                       objects=[dict(cls=o['cls'], x=o['x'], y=o['y'], h=o['h'], state=o['state'],
                                     posture=o['posture'], yaw=math.degrees(o['yaw']))
                                for o in self.objects.values()],
                       box_h=self.spec.get('box_h', 0.205),
                       bins=[dict(cls=b[0], tag=b[1], x=b[2], y=b[3], yaw=b[4], tag_xy=list(self.tag_point(b)))
                             for b in self.bins],
                       bin_size=list(self.spec.get('bin_size', (0.2, 0.2))), draw_bins=self.spec.get('draw_bins', True),
                       arena_usd=self.spec.get('arena_usd', ''), size=list(self.spec.get('size', (2.0, 2.3))),
                       walls=[list(w) for w in self.fixed],
                       boxes=[list(b) for b in self.real_boxes],
                       dynamic=list(self.dynamic) if self.dynamic else None,
                       mission=(self.mission.state_line if self.mission else ''))
        self.world_pub.publish(String(data=json.dumps(msg)))

    def list_controllers(self, req, res):
        res.controller = [ControllerState(name=n, state='active') for n in
                          ('joint_state_broadcaster', 'diff_drive_controller', 'arm_controller', 'gripper_controller')]
        return res

    def trajectory(self, gh, names):
        traj = gh.request.trajectory
        if not traj.points:
            gh.succeed()
            return FollowJointTrajectory.Result()
        last = traj.points[-1]
        dur = last.time_from_start.sec + last.time_from_start.nanosec * 1e-9
        with self.lock:
            start = {n: self.joints[n] for n in traj.joint_names}
        t0 = time.time()
        while True:
            if gh.is_cancel_requested:
                gh.canceled()
                return FollowJointTrajectory.Result()
            k = min(1.0, (time.time() - t0) / max(dur, 1e-3))
            with self.lock:
                for n, p in zip(traj.joint_names, last.positions):
                    self.joints[n] = start[n] + (p - start[n]) * k
            if k >= 1.0:
                break
            time.sleep(0.02)
        gh.succeed()
        return FollowJointTrajectory.Result()

    # ---- driving ---------------------------------------------------------------------------------------------
    def check_bumps(self):
        self.check_arm_out()
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        for k, o in self.objects.items():
            if o['state'] != 'floor' or (k, self.recorded(o)) in self.bumped:
                continue
            dx, dy = o['x'] - x, o['y'] - y
            fx, fy = c * dx + s * dy, -s * dx + c * dy
            if FOOT[0] - 0.02 < fx < FOOT[1] + 0.02 and abs(fy) < FOOT[2] + 0.02:   # object centre 3 cm inside
                self.bumped.add((k, self.recorded(o)))   # once before it is recorded, once after
                print(f'  !! drove into {o["cls"]} at ({o["x"]:.2f}, {o["y"]:.2f}) before it was recorded'
                      if not self.recorded(o) else f'  !! drove into recorded {o["cls"]}', flush=True)
                if os.environ.get('WORLD_DEBUG'):
                    print(f'  .. robot ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg), v {self.twist[0]:.2f} '
                          f'w {self.twist[1]:.2f}, {self.motion}; object at {fx:+.2f} ahead, {fy:+.2f} left', flush=True)

    def check_arm_out(self):
        """Issue #29: the base moves while the arm is off the drive pose (empty) / carry pose (holding)."""
        v, w = self.twist
        if abs(v) < 0.01 and abs(w) < 0.05:
            return
        want = self.arm_pose('carry' if self.held else 'drive')
        off = max(abs(self.joints[n] - q) for n, q in zip(('joint1', 'joint2', 'joint3', 'joint4'), want))
        if off > 0.10:
            if self.arm_out == 0:
                print(f'  !! driving with the arm {off:.2f} rad off its travel pose (issue #29)', flush=True)
            self.arm_out += 1

    def recorded(self, o):
        return self.grid_value(o['x'], o['y']) == 100 and not self.occupied(o['x'], o['y'], lidar=False)

    def publish_scan(self):
        """LiDAR on base_footprint: 180 beams, 3 m, walls and the box that appeared; the rear +-19 deg (arm mount) is
        blind (NaN, as scan_self_filter leaves it)."""
        with self.lock:
            x, y, yaw = self.pose
        n, rmax = 180, 3.0
        sc = LaserScan()
        sc.header.stamp = self.get_clock().now().to_msg()
        sc.header.frame_id = 'base_footprint'
        sc.angle_min, sc.angle_increment = -math.pi, 2.0 * math.pi / n
        sc.angle_max = sc.angle_min + (n - 1) * sc.angle_increment
        sc.range_min, sc.range_max = 0.05, rmax
        ranges = []
        for i in range(n):
            a = sc.angle_min + i * sc.angle_increment
            if abs(abs(a) - math.pi) < math.radians(19):
                ranges.append(float('nan'))
                continue
            c, s_ = math.cos(yaw + a), math.sin(yaw + a)
            r, hit = 0.12, float('inf')
            while r < rmax:
                if self.occupied(x + r * c, y + r * s_):
                    hit = r
                    break
                r += 0.02
            ranges.append(hit)
        sc.ranges = ranges
        self.scan_pub.publish(sc)

    def drive_to(self, x, y, yaw, should_stop, check_lidar=True, speed=SPEED):
        """Move the pose there; False if should_stop() or the LiDAR-seen box blocks the next step."""
        while True:
            if should_stop():
                self.twist = (0.0, 0.0)
                return False
            with self.lock:
                px, py, pyaw = self.pose
                dx, dy = x - px, y - py
                dist = math.hypot(dx, dy)
                dyaw = math.atan2(math.sin(yaw - pyaw), math.cos(yaw - pyaw))
                if dist < 1e-3 and abs(dyaw) < 1e-3:
                    self.pose = [x, y, yaw]
                    self.twist = (0.0, 0.0)
                    return True
                step = speed * 0.05
                nx_, ny_ = (px + dx / dist * step, py + dy / dist * step) if dist > step else (x, y)
                nyaw = pyaw + max(-TURN * 0.05, min(TURN * 0.05, dyaw))
                if check_lidar and ((self.dynamic and self.footprint_hits(nx_, ny_, nyaw, objects=False))
                                    or self.box_hit(nx_, ny_, nyaw)):
                    self.twist = (0.0, 0.0)
                    self.box_holds += 1
                    return None                  # collision monitor: hold
                self.pose = [nx_, ny_, nyaw]
                self.twist = (SPEED if dist > 1e-3 else 0.0, TURN if abs(dyaw) > 1e-3 else 0.0)
                self.check_bumps()
            time.sleep(0.05)

    def box_hit(self, x, y, yaw):
        """The footprint at (x, y, yaw) on a box standing now (map or not; the planner keeps off the map ones, the
        collision monitor holds the robot at any)."""
        if not self.real_boxes:
            return False
        c, s = math.cos(yaw), math.sin(yaw)
        fx = FOOT[0]
        while fx <= FOOT[1] + 1e-9:
            fy = -FOOT[2]
            while fy <= FOOT[2] + 1e-9:
                px, py = x + c * fx - s * fy, y + s * fx + c * fy
                if any(b[0] <= px <= b[2] and b[1] <= py <= b[3] for b in self.real_boxes):
                    return True
                fy += RES / 2
            fx += RES / 2
        return False

    def maybe_vanish(self, poses):
        """--box-vanish: on the 3rd drive the box of the map nearest its path is taken away (the map keeps it)."""
        if not self.spec.get('vanish') or self.vanished or self.drives < 3 or not poses:
            return
        cands = [b for b in self.real_boxes if b in self.map_boxes]
        if not cands:
            return
        def dist(b):
            cx, cy = (b[0] + b[2]) / 2, (b[1] + b[3]) / 2
            return min(math.hypot(px - cx, py - cy) for px, py, _ in poses)
        b = min(cands, key=dist)
        with self.lock:
            self.real_boxes = [r for r in self.real_boxes if r != b]
            self.walls = self.fixed + self.real_boxes
            self.static_occ = self.rasterize(self.walls, bins=True)
            self.vanished = b
        print(f'  !! the map box at ({(b[0] + b[2]) / 2:.2f}, {(b[1] + b[3]) / 2:.2f}) was taken away '
              f'({dist(b):.2f} m from the path; the map still has it)', flush=True)

    def clear_dynamic_later(self):
        """--box-clear-after T: the box that appeared is taken away T s later (2026-12-11: boxes block the way and are
        soon taken away)."""
        t = self.spec.get('dynamic_clear')
        if not t:
            return

        def clear():
            time.sleep(t)
            with self.lock:
                b, self.dynamic = self.dynamic, None
            if b:
                print(f'  !! the box at ({(b[0] + b[2]) / 2:.2f}, {(b[1] + b[3]) / 2:.2f}) was taken away after {t:.0f} s',
                      flush=True)
        threading.Thread(target=clear, daemon=True).start()

    def maybe_spawn_dynamic(self, poses=None, approach=False):
        d = self.spec.get('dynamic')
        if d in ('ahead', 'narrow'):   # on the first long drive from the 2nd on: a box across the path 0.45 m ahead
            if self.dynamic is not None or self.drives < 2 or approach or not poses:   # (narrow: where the way is
                return                                                               # narrowest, 0.45 m on)
            along = [0.0]
            for a, b in zip(poses, poses[1:]):
                along.append(along[-1] + math.hypot(b[0] - a[0], b[1] - a[1]))
            if along[-1] < 0.9:
                return
            k = next(i for i, s_ in enumerate(along) if s_ >= 0.45)
            if d == 'narrow':
                def width(i):   # free width across the path at pose i (each side up to 0.5 m)
                    x, y = poses[i][0], poses[i][1]
                    nx_, ny_ = poses[min(i + 1, len(poses) - 1)][0] - x, poses[min(i + 1, len(poses) - 1)][1] - y
                    n = math.hypot(nx_, ny_) or 1.0
                    px, py = -ny_ / n, nx_ / n
                    w = 0.0
                    for sgn in (1, -1):
                        r = 0.0
                        while r < 0.5 and not self.occupied(x + sgn * r * px, y + sgn * r * py, lidar=False):
                            r += 0.01
                        w += r
                    return w
                cand = [i for i, s_ in enumerate(along) if 0.45 <= s_ <= along[-1] - 0.35]
                if cand:
                    k = min(cand, key=width)
            cx, cy = poses[k][0], poses[k][1]
            nxt = poses[min(k + 1, len(poses) - 1)]
            hx, hy = (0.035, 0.1025) if abs(nxt[0] - cx) >= abs(nxt[1] - cy) else (0.1025, 0.035)
            with self.lock:
                self.dynamic = (cx - hx, cy - hy, cx + hx, cy + hy)
            self.spec = dict(self.spec, dynamic=None)
            print(f'  !! a box appeared across the path at ({cx:.2f}, {cy:.2f}), {along[k]:.2f} m ahead', flush=True)
            self.clear_dynamic_later()
            return
        if d and self.dynamic is None and self.drives >= 2:
            def appear():
                time.sleep(d[4] * 0.25)
                with self.lock:
                    self.dynamic = d[:4]
                print(f'  !! a box appeared at ({d[0]:.2f}..{d[2]:.2f}, {d[1]:.2f}..{d[3]:.2f}) during a drive', flush=True)
                self.clear_dynamic_later()
            threading.Thread(target=appear, daemon=True).start()
            self.spec = dict(self.spec, dynamic=None)

    # ---- driving the TrackGoal motions -------------------------------------------------------------------
    def twist_msg(self, v, w=0.0):
        t = TwistStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.twist.linear.x = float(v)
        t.twist.angular.z = float(w)
        return t

    def follow_path(self, gh):
        """Differential drive, pure pursuit (0.12 m lookahead): 0.20 m/s, 0.04 m/s in the Approach controller; turns
        in place when the path points more than 45 deg away; ends on the last pose and turns to its heading. Stops
        and holds (collision monitor: /cmd_vel_nav moves, /cmd_vel zero) when the LiDAR-seen box is in the way."""
        me = self.follow_goal
        self.drives += 1
        poses = [(p.pose.position.x, p.pose.position.y, q_yaw(p.pose.orientation)) for p in gh.request.path.poses]
        if gh.request.controller_id == 'Reverse':
            return self.follow_reverse(gh, me, poses)
        approach = gh.request.controller_id == 'Approach'
        self.maybe_spawn_dynamic(poses, approach)
        self.maybe_vanish(poses)
        self.motion = f'follow_path {len(poses)} poses from ({poses[0][0]:.2f}, {poses[0][1]:.2f}) to ' \
            f'({poses[-1][0]:.2f}, {poses[-1][1]:.2f}, {math.degrees(poses[-1][2]):.0f} deg)'
        vmax, look, dt = (V_APPROACH if approach else SPEED), LOOKAHEAD, 0.05
        superseded = lambda: self.follow_goal != me or gh.is_cancel_requested  # noqa: E731
        near = 0
        while True:
            if superseded():
                self.twist = (0.0, 0.0)
                return self.finish(gh, FollowPath.Result())
            with self.lock:
                x, y, yaw = self.pose
            while near + 1 < len(poses) and (math.hypot(poses[near + 1][0] - x, poses[near + 1][1] - y)
                                             <= math.hypot(poses[near][0] - x, poses[near][1] - y) + 0.005):
                near += 1
            remaining = math.hypot(poses[near][0] - x, poses[near][1] - y) + sum(
                math.hypot(poses[k + 1][0] - poses[k][0], poses[k + 1][1] - poses[k][1]) for k in range(near, len(poses) - 1))
            apd = getattr(gh.request, 'approach_distance', 0.0)
            if apd > 0.0 and remaining <= apd and not approach:   # control switches to APPROACH by itself
                approach, vmax = True, V_APPROACH
                gh.mode = TrackStatus.MODE_APPROACH
            fb = FollowPath.Feedback()
            fb.tracking_feedback.remaining_path_length = float(remaining)
            fb.tracking_feedback.distance_to_goal = float(remaining)
            gh.publish_feedback(fb)
            gx, gy, gyaw = poses[-1]
            dgoal = math.hypot(gx - x, gy - y)
            if dgoal < 0.02:
                remaining = 0.0
            behind = math.cos(math.atan2(gy - y, gx - x) - yaw) < 0.0
            if 0.0 < remaining and dgoal < 0.15 and behind:   # goal just behind: back straight onto it, like the
                ok = self.drive_to(gx, gy, yaw, superseded, check_lidar=False, speed=0.05)   # precise approach
                if not ok:
                    return self.finish(gh, FollowPath.Result())
                continue
            if remaining < 0.01:   # on the goal: turn to its heading, done
                if self.drive_to(gx, gy, gyaw, superseded, check_lidar=False):
                    gh.succeed()
                    return FollowPath.Result()
                return self.finish(gh, FollowPath.Result())
            tgt = next(((px, py) for px, py, _ in poses[near:] if math.hypot(px - x, py - y) >= look), (gx, gy))
            alpha = math.atan2(math.sin(math.atan2(tgt[1] - y, tgt[0] - x) - yaw), math.cos(math.atan2(tgt[1] - y, tgt[0] - x) - yaw))
            if abs(alpha) > math.radians(45):
                v, w = 0.0, math.copysign(ROTATE_W, alpha)   # rotation shim: turn on the spot (lateral rotate_w)
            else:
                v = min(vmax, 0.02 + remaining)
                w = max(-W_MAX, min(W_MAX, 2.0 * v * math.sin(alpha) / max(math.hypot(tgt[0] - x, tgt[1] - y), 1e-3)))
            nyaw = yaw + w * dt
            nx_, ny_ = x + v * math.cos(nyaw) * dt, y + v * math.sin(nyaw) * dt
            if math.hypot(gx - nx_, gy - ny_) < v * dt and near >= len(poses) - 3:
                nx_, ny_ = gx, gy
            if (self.dynamic and self.footprint_hits(nx_, ny_, nyaw, objects=False)) or self.box_hit(nx_, ny_, nyaw):
                self.box_holds += 1
                self.twist = (0.0, 0.0)          # collision monitor holds the robot until the goal is cancelled
                self.cmd_nav.publish(self.twist_msg(max(v, 0.08)))
                self.cmd_out.publish(self.twist_msg(0.0))
                time.sleep(dt)
                continue
            with self.lock:
                self.pose = [nx_, ny_, nyaw]
                self.twist = (v, w)
                self.check_bumps()
            time.sleep(dt)

    def follow_reverse(self, gh, me, poses):
        """The 'Reverse' controller (back out the way it came in, reverse_out): pure pursuit driving backward at
        0.05 m/s, 0.10 m lookahead, facing away from the travel direction; no turn on the spot, ends on the last pose
        as it stands (the next plan turns)."""
        self.motion = f'back out along {len(poses)} poses to ({poses[-1][0]:.2f}, {poses[-1][1]:.2f})'
        v, look, dt = -0.05, 0.10, 0.05
        superseded = lambda: self.follow_goal != me or gh.is_cancel_requested  # noqa: E731
        near = 0
        while True:
            if superseded():
                self.twist = (0.0, 0.0)
                return self.finish(gh, FollowPath.Result())
            with self.lock:
                x, y, yaw = self.pose
            while near + 1 < len(poses) and (math.hypot(poses[near + 1][0] - x, poses[near + 1][1] - y)
                                             <= math.hypot(poses[near][0] - x, poses[near][1] - y) + 0.005):
                near += 1
            gx, gy, _ = poses[-1]
            if math.hypot(gx - x, gy - y) < 0.01 or (near == len(poses) - 1 and
                                                     math.cos(math.atan2(gy - y, gx - x) - yaw) > 0.0):
                self.twist = (0.0, 0.0)   # on the last pose (or just past it)
                gh.succeed()
                return FollowPath.Result()
            tgt = next(((px, py) for px, py, _ in poses[near:] if math.hypot(px - x, py - y) >= look), (gx, gy))
            back = yaw + math.pi   # the robot's rear leads
            a = math.atan2(tgt[1] - y, tgt[0] - x) - back
            alpha = math.atan2(math.sin(a), math.cos(a))
            w = max(-W_MAX, min(W_MAX, 2.0 * abs(v) * math.sin(alpha) / max(math.hypot(tgt[0] - x, tgt[1] - y), 1e-3)))
            nyaw = yaw + w * dt
            nx_, ny_ = x + v * math.cos(nyaw) * dt, y + v * math.sin(nyaw) * dt
            with self.lock:
                self.pose = [nx_, ny_, nyaw]
                self.twist = (v, w)
                self.check_bumps()
            time.sleep(dt)

    def finish(self, gh, result):
        if gh.is_cancel_requested:
            gh.canceled()
        else:
            gh.abort()
        return result

    def straight(self, gh, d, result):
        """BackUp (d < 0) / DriveOnHeading (d > 0) like Nav2's check on the local costmap (walls, boxes, recorded
        floor objects): the footprint at the end, and for a move longer than the footprint also every 0.15 m from
        one footprint length on (the poses between that no longer overlap the start)."""
        with self.lock:
            x, y, yaw = self.pose
        c, s_ = math.cos(yaw), math.sin(yaw)
        checks, s = [abs(d)], FOOT[1] - FOOT[0]
        while s < abs(d):
            checks.append(s)
            s += 0.15
        for s in checks:
            tx, ty = x + math.copysign(s, d) * c, y + math.copysign(s, d) * s_
            if self.footprint_hits(tx, ty, yaw, objects=True):
                if os.environ.get('WORLD_DEBUG'):
                    print(f'  .. {"backup" if d < 0 else "drive_on_heading"} {abs(d):.2f} m from ({x:.2f}, {y:.2f}, '
                          f'{math.degrees(yaw):.0f} deg) refused: {self.footprint_hit_info(tx, ty, yaw)}', flush=True)
                return self.finish(gh, result)
        self.motion = f'{"backup" if d < 0 else "drive_on_heading"} {abs(d):.2f} m'
        ok = self.drive_to(x + d * c, y + d * s_, yaw, lambda: gh.is_cancel_requested,
                           speed=max(gh.request.speed, 0.03))
        return self.finish(gh, result) if not ok else (gh.succeed() or result)

    def spin(self, gh):
        with self.lock:
            x, y, yaw = self.pose
        target = yaw + gh.request.target_yaw
        for k in range(1, 9):   # the footprint sweeps: check a few intermediate yaws
            if self.footprint_hits(x, y, yaw + gh.request.target_yaw * k / 8, objects=False):
                return self.finish(gh, Spin.Result())
        self.motion = f'spin {math.degrees(gh.request.target_yaw):.0f} deg'
        ok = self.drive_to(x, y, target, lambda: gh.is_cancel_requested)
        return self.finish(gh, Spin.Result()) if not ok else (gh.succeed() or Spin.Result())

    # ---- perception ------------------------------------------------------------------------------------------
    def visible(self, q, t, x, y, z):
        """Camera optical coordinates of (x, y, z) if in the colour image, not under the jaw, not behind a wall."""
        p = rot(q, (x - t.x, y - t.y, z - t.z), inverse=True)
        if p[2] <= 0.05 or abs(math.atan2(p[0], p[2])) > HFOV or abs(math.atan2(p[1], p[2])) > VFOV:
            return None
        if p[0] / p[2] > math.tan(math.radians(8.6)) and p[1] / p[2] > math.tan(math.radians(0.9)):
            return None   # closed jaw: lower right of the image (u > 400, v > 250 px)
        d = math.hypot(x - t.x, y - t.y)
        steps = max(1, int(d / (RES / 2)))
        for k in range(steps - 1):
            if self.occupied(t.x + (x - t.x) * k / steps, t.y + (y - t.y) * k / steps):
                return None
        return p

    def detect(self, gh):
        res = Detect.Result()
        time.sleep(0.15)
        try:
            tf = self.tf.lookup_transform('map', 'camera_color_optical_frame', rclpy.time.Time())
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'detect: no camera TF ({e})')
            res.floor_valid = False
            gh.succeed()
            return res
        q, t = tf.transform.rotation, tf.transform.translation
        res.header.frame_id = 'camera_color_optical_frame'
        res.header.stamp = tf.header.stamp
        n = rot(q, (0.0, 0.0, 1.0), inverse=True)
        res.floor_plane = [float(n[0]), float(n[1]), float(n[2]), float(t.z)]
        res.floor_valid = True
        fwd = rot(q, (0.0, 0.0, 1.0))
        heading = math.atan2(fwd[1], fwd[0])   # camera forward projected on the floor
        for o in self.objects.values():
            if o['state'] != 'floor':
                continue
            p = self.visible(q, t, o['x'], o['y'], 0.0)
            if p is not None:
                yaw = 0.0
                if o['posture'] == POSTURE_LYING:   # long axis, counterclockwise from the camera heading, (-90, 90]
                    yaw = math.atan2(math.sin(o['yaw'] - heading), math.cos(o['yaw'] - heading))
                    yaw = yaw - math.pi if yaw > math.pi / 2 else yaw + math.pi if yaw <= -math.pi / 2 else yaw
                res.detections.append(Detection(object_class=o['cls'], position=Point(x=p[0], y=p[1], z=p[2]),
                                                posture=int(o['posture']), yaw=float(yaw),
                                                height=float(o['h']), confidence=0.9))
        if gh.request.detect_bins:
            for b in self.bins:
                cls, tag = b[0], b[1]
                tx, ty = self.tag_point(b)
                fc, fs = math.cos(math.radians(b[4])), math.sin(math.radians(b[4]))
                p = self.visible(q, t, tx, ty, TAG_Z)
                # Read only from the front, facing it: within TAG_RANGE, the tag within 15 deg of the camera heading,
                # the camera within 25 deg of the bin's facing direction.
                fwd = rot(q, (0.0, 0.0, 1.0))
                heading = math.atan2(fwd[1], fwd[0])
                to_tag = math.atan2(ty - t.y, tx - t.x)
                off_axis = abs(math.atan2(math.sin(to_tag - heading), math.cos(to_tag - heading)))
                off_face = abs(math.atan2(math.sin(to_tag - math.radians(b[4])), math.cos(to_tag - math.radians(b[4]))))
                if (p is not None and math.hypot(tx - t.x, ty - t.y) <= TAG_RANGE and (t.x - tx) * fc + (t.y - ty) * fs < 0
                        and off_axis <= math.radians(15) and off_face <= math.radians(25)):
                    pf = rot(q, (tx - t.x, ty - t.y, -t.z), inverse=True)   # floor point below the tag
                    res.detections.append(Detection(object_class='bin_tag', tag_id=tag,
                                                    position=Point(x=pf[0], y=pf[1], z=pf[2]), confidence=0.9))
                    if self.spec.get('why_tags'):
                        print(f'  .. tag {tag} ({cls}) read', flush=True)
                elif self.spec.get('why_tags') and math.hypot(tx - t.x, ty - t.y) <= TAG_RANGE + 0.2:
                    c = rot(q, (tx - t.x, ty - t.y, TAG_Z - t.z), inverse=True)
                    right, below = (math.degrees(math.atan2(c[0], c[2])), math.degrees(math.atan2(c[1], c[2])))
                    why = ('behind the camera' if c[2] <= 0.05 else
                           f'out of the image (limits {math.degrees(HFOV):.1f} / {math.degrees(VFOV):.1f})'
                           if abs(right) > math.degrees(HFOV) or abs(below) > math.degrees(VFOV) else
                           'under the gripper jaw (right > 8.6, below > 0.9)' if p is None and right > 8.6 and below > 0.9 else
                           'behind a wall or box' if p is None else
                           f'too far (> {TAG_RANGE} m)' if math.hypot(tx - t.x, ty - t.y) > TAG_RANGE else
                           'seen from behind' if (t.x - tx) * fc + (t.y - ty) * fs >= 0 else
                           'not in front of the camera heading (> 15 deg)' if off_axis > math.radians(15) else
                           'not in front of the bin (> 25 deg)')
                    print(f'  .. tag {tag} ({cls}) not read: {why}; at {math.hypot(tx - t.x, ty - t.y):.2f} m, '
                          f'{right:+.1f} deg right, {below:+.1f} deg below, off axis {math.degrees(off_axis):.0f}, '
                          f'off face {math.degrees(off_face):.0f} deg', flush=True)
        gh.succeed()
        return res

    # ---- executors -------------------------------------------------------------------------------------------
    def to_map(self, pose):
        with self.lock:
            x, y, yaw = self.pose
        px, py = pose.position.x, pose.position.y
        return x + math.cos(yaw) * px - math.sin(yaw) * py, y + math.sin(yaw) * px + math.cos(yaw) * py

    def set_gripper(self, v):
        with self.lock:
            self.joints['gripper_left_joint'] = v

    # ---- arm motion of the executors (OpenMANIPULATOR-X planar IK on the URDF chain) --------------------------
    # base_link is 0.01 m above the floor; joint2 (shoulder) is above joint1's axis, 0.080 m behind base_link and
    # 0.1775 m above the floor. Planar chain after joint2 (x forward, z up; +angle tips it down): (0.024, 0.128),
    # after joint3 (0.124, 0), after joint4 to the grasp point between the fingers (0.135, -0.0016).
    SHOULDER_X, SHOULDER_Z = -0.080, 0.1775
    ARM_LIMITS = {'joint2': (-2.136, 1.571), 'joint3': (-1.08, 1.571), 'joint4': (-1.30, 2.042)}   # robot:=mine, wrist D435

    @staticmethod
    def _rot(theta, v):
        return (v[0] * math.cos(theta) + v[1] * math.sin(theta), -v[0] * math.sin(theta) + v[1] * math.cos(theta))

    def ik(self, x, y, z):
        """Joint angles that put the grasp point at (x, y, z) (base_link x, y; z above the floor), the gripper as
        steep as the limits allow (90 deg down first, then less). None if out of reach."""
        q1 = math.atan2(y, x - self.SHOULDER_X)
        r = math.hypot(x - self.SHOULDER_X, y)
        tz = z - self.SHOULDER_Z
        a = math.hypot(0.024, 0.128)          # shoulder -> elbow
        a0 = math.atan2(0.024, 0.128)         # elbow offset from straight up at q2 = 0
        b = 0.124                             # elbow -> wrist
        for pitch_deg in range(90, -1, -5):   # gripper angle below horizontal
            th4 = math.radians(pitch_deg)
            ex, ez = self._rot(th4, (0.135, -0.0016))
            wx, wz = r - ex, tz - ez          # wrist (joint4) position
            d = math.hypot(wx, wz)
            if d > a + b - 1e-4 or d < abs(a - b) + 1e-4:
                continue
            # elbow: angle between the links; try both elbow configurations
            cos_g = (a * a + b * b - d * d) / (2 * a * b)
            for sign in (1, -1):
                g = math.acos(max(-1.0, min(1.0, cos_g)))
                # direction of the shoulder link in the plane, from the law of cosines
                alpha = math.atan2(wz, wx)
                beta = math.acos(max(-1.0, min(1.0, (a * a + d * d - b * b) / (2 * a * d))))
                phi1 = alpha + sign * beta                 # angle of link a above horizontal
                # link a at q2 = 0 points up and slightly forward: angle above horizontal = pi/2 - a0; +q2 tips down
                q2 = (math.pi / 2 - a0) - phi1
                phi2 = phi1 - sign * (math.pi - g)         # angle of link b above horizontal
                th3 = -phi2                                # cumulative pitch down of link b
                q3 = th3 - q2
                q4 = th4 - th3
                q = {'joint1': q1, 'joint2': q2, 'joint3': q3, 'joint4': q4}
                if not all(lo <= q[n] <= hi for n, (lo, hi) in self.ARM_LIMITS.items()):
                    continue
                # check by FK
                px, pz = (0.0, 0.0)
                for v, th in (((0.024, 0.128), q2), ((0.124, 0.0), q2 + q3), ((0.135, -0.0016), q2 + q3 + q4)):
                    dx_, dz_ = self._rot(th, v)
                    px, pz = px + dx_, pz + dz_
                if math.hypot(px - r, pz - tz) < 0.005:
                    return q
        return None

    def move_arm(self, target, seconds, cancelled):
        with self.lock:
            start = {n: self.joints[n] for n in target}
        t0 = time.time()
        while True:
            if cancelled():
                return False
            k = min(1.0, (time.time() - t0) / seconds)
            k = k * k * (3 - 2 * k)   # smooth start and stop
            with self.lock:
                for n, v in target.items():
                    self.joints[n] = start[n] + (v - start[n]) * k
            if k >= 1.0:
                return True
            time.sleep(0.02)

    def reach(self, x, y, z, seconds, cancelled):
        q = self.ik(x, y, z)
        if q is None:
            print(f'  .. arm cannot reach ({x:.2f}, {y:.2f}, {z:.2f}) in base_link', flush=True)
            return False
        return self.move_arm(q, seconds, cancelled)

    def execute_pick(self, gh):
        res = ExecutePick.Result()
        cancelled = lambda: gh.is_cancel_requested  # noqa: E731
        pose = gh.request.object_pose.pose
        mx, my = self.to_map(pose)
        cand = [k for k, o in self.objects.items() if o['state'] == 'floor']
        k = min(cand, key=lambda k: math.hypot(self.objects[k]['x'] - mx, self.objects[k]['y'] - my), default=None)
        if k is None or math.hypot(self.objects[k]['x'] - mx, self.objects[k]['y'] - my) > 0.05:
            res.fault = FaultCode(code='F20', detail='nothing there')
            gh.succeed()
            return res
        o = self.objects[k]
        gz = float(gh.request.grasp_height) or 0.7 * o['h']
        bx, by = pose.position.x, pose.position.y
        ok = (self.move_arm({'gripper_left_joint': GRIP_OPEN}, 0.5, cancelled) and
              self.reach(bx, by, gz + 0.06, 1.6, cancelled) and self.reach(bx, by, gz, 1.0, cancelled))
        if not ok and self.spec.get('assume_grasp') and not cancelled():
            print(f'  .. grasp pose out of IK reach, picked anyway (assume_grasp)', flush=True)
            ok = True
        if not ok:
            res.fault = FaultCode(code='F20', detail='cannot reach the grasp pose')
            gh.succeed()
            return res
        if self.spec.get('miss') == 'all' and o['cls'] == 'can' or self.spec.get('miss') is True and k not in self.missed:
            self.missed.add(k)
            self.move_arm({'gripper_left_joint': GRIP_CLOSED}, 0.5, cancelled)   # closes on nothing
            self.reach(bx, by, gz + 0.06, 0.8, cancelled)
            res.fault = FaultCode(code='F21', detail='missed (scenario)')
        else:
            self.move_arm({'gripper_left_joint': 0.0}, 0.5, cancelled)     # the jaws stop on the object
            o['state'] = 'held'
            o['x0'], o['y0'] = o['x'], o['y']                                 # where it lay (WORLD_DEBUG)
            self.held = k
            self.reach(bx, by, gz + 0.08, 1.0, cancelled)                    # lift
            res.success = True
        gh.succeed()
        return res

    def execute_place(self, gh):
        res = ExecutePlace.Result()
        cancelled = lambda: gh.is_cancel_requested  # noqa: E731
        k = self.held
        if not k:
            res.fault = FaultCode(code='F22', detail='nothing held')
            gh.succeed()
            return res
        o = self.objects[k]
        pose = gh.request.place_pose.pose
        px, py = pose.position.x, pose.position.y
        if gh.request.bin_class == 'floor':   # set it down on the floor, open, lift
            gz = 0.7 * o['h']
            self.reach(px, py, gz + 0.06, 1.4, cancelled) and self.reach(px, py, gz, 0.8, cancelled)
            self.move_arm({'gripper_left_joint': GRIP_OPEN}, 0.5, cancelled)
            x, y = self.to_map(pose)
            o.update(x=x, y=y, state='floor')
            self.held = None
            self.reach(px, py, gz + 0.08, 0.8, cancelled)
            res.success = True
            print(f'  .. put {o["cls"]} down on the floor at ({x:.2f}, {y:.2f})', flush=True)
            gh.succeed()
            return res
        with self.lock:
            x, y, _ = self.pose
        near = min(self.bins, key=lambda b: math.hypot(b[2] - x, b[3] - y))
        if BIN_OF[o['cls']] != gh.request.bin_class or gh.request.bin_class != near[0]:
            res.fault = FaultCode(code='F31', detail=f'{o["cls"]} not into the {near[0]} bin')
            gh.succeed()
            return res
        # over the bin opening (bin 0.16 m high): reach toward the bin centre as far as the arm goes, 0.26 m up
        reach_to = None
        for frac in (1.0, 0.9, 0.8, 0.7, 0.6):
            if self.ik(px * frac, py * frac, 0.26) is not None:
                reach_to = (px * frac, py * frac)
                break
        if reach_to:
            self.reach(reach_to[0], reach_to[1], 0.26, 1.6, cancelled)
        self.move_arm({'gripper_left_joint': GRIP_OPEN}, 0.5, cancelled)
        o.update(x=near[2], y=near[3], state='placed')   # it drops into the bin
        self.held = None
        res.success = True
        gh.succeed()
        return res

    def on_event(self, m):
        if m.machine == MissionEvent.MACHINE_HARDWARE:
            return
        line = f'{STATES.get(m.from_state, "?")} -> {STATES.get(m.to_state, "?")}  {m.reason}'
        key = m.reason.split(':')[0]
        (self.actions if key.startswith('act/') else self.events).append(key)   # act/<key>: behaviour, no row
        print(f'  {line}', flush=True)


def mission_overrides(spec, path):
    vp = [v for x, y, a in spec['route'] for v in (float(x), float(y), float(a))]
    bins = [v for b in spec.get('bins_config', spec.get('bins', BINS)) for v in (b[2] + 0.06, b[3] - 0.05, b[4])]   # approximate, 8 cm off
    bins_ = sorted(spec.get('bins', BINS), key=lambda b: b[1])   # tag table by id (30 can, 31 plastic, 32 paper), not by slot
    o = {
        'hardware_state_machine': {'ros__parameters': {
            'watch': ['/odom:nav_msgs/msg/Odometry', '/joint_states:sensor_msgs/msg/JointState'],
            'battery': {'enabled': False},
            'cancel_actions': ['/detect', '/arm_controller/follow_joint_trajectory',
                               '/gripper_controller/follow_joint_trajectory']}},
        'planning_master': {'ros__parameters': {
            'search': {'settle': 0.1},
            'target_planner': {'viewpoints': vp, 'bin_poses': bins, 'bin_tag_ids': [int(b[1]) for b in bins_],
                               'bin_tag_classes': [b[0] for b in bins_]},
        }},
    }
    if spec.get('real_arm'):   # mission.yaml arm.speed / min_duration and search.settle
        del o['planning_master']['ros__parameters']['search']
    if spec.get('bin_check_distance'):   # --bin-check-distance: try another tag reading distance
        o['planning_master']['ros__parameters']['target_planner']['bin_check_distance'] = float(spec['bin_check_distance'])
    if spec.get('no_route'):   # --no-route: no viewpoints, as config/mission.yaml (the robot heads for the bins first)
        del o['planning_master']['ros__parameters']['target_planner']['viewpoints']
    if spec.get('no_turn_room'):   # --no-turn-room: the old behaviour, to compare
        o['planning_master']['ros__parameters']['turn_clearance'] = {'enabled': False}
    if spec.get('no_approach_turn'):   # --no-approach-turn: approach variants as given, to compare
        o['planning_master']['ros__parameters']['target_planner']['approach_turn_deg'] = 0.0
    for kv in spec.get('param') or []:   # --param search.scan_at_start=true: any planning_master parameter
        key, value = kv.split('=', 1)
        node = o['planning_master']['ros__parameters']
        *parents, leaf = key.split('.')
        for k in parents:
            node = node.setdefault(k, {})
        node[leaf] = yaml.safe_load(value)
    path.write_text(yaml.safe_dump(o))


def describe(spec):
    """Layout lines for the terminal (p3_random)."""
    names = {POSTURE_STANDING: 'standing', POSTURE_LYING: 'lying'}
    print(f"  seed {spec.get('seed')}, start {spec['start']}", flush=True)
    for i, b in enumerate(spec['bins']):
        print(f'  bin {i} ({b[2]:.2f}, {b[3]:.2f}): {b[0]}, AprilTag {b[1]}', flush=True)
    for o in spec['objects']:
        print(f"  object {o[0]:6s} ({o[1]:.2f}, {o[2]:.2f}) {names.get(o[4] if len(o) > 4 else 0, '?')}"
              + (f', long axis {o[5]:.0f} deg' if len(o) > 5 and o[4] == POSTURE_LYING else ''), flush=True)
    real = [tuple(b) for b in spec.get('real_boxes', spec.get('boxes', []))]
    in_map = [tuple(b) for b in spec.get('boxes', [])]
    for i, b in enumerate(in_map + [b for b in real if b not in in_map]):
        where = ('in the map, standing' if b in in_map and b in real else 'in the map, GONE' if b in in_map
                 else 'NOT in the map, standing')
        print(f'  box {i} centre ({(b[0] + b[2]) / 2:.2f}, {(b[1] + b[3]) / 2:.2f}), '
              f'{b[2] - b[0]:.2f} x {b[3] - b[1]:.2f} m, {spec.get("box_h", 0.205):.2f} m tall: {where}', flush=True)
    if spec.get('vanish'):
        print('  a box of the map is taken away on the 3rd drive', flush=True)
    if spec.get('dynamic'):
        print(f"  a box appears across the path on a long drive from the 2nd on ({spec['dynamic']})"
              + (f", taken away {spec['dynamic_clear']:.0f} s later" if spec.get('dynamic_clear') else ''), flush=True)


def run(name, timeout, ws_env, spec=None, hold=False):
    spec = spec or WORLDS[name]
    tmp = Path(tempfile.mkdtemp(prefix=f'mission_flow_{name}_'))
    mission_overrides(spec, tmp / 'overrides.yaml')
    urdf = subprocess.run(['xacro', str(REPO / 'turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf.xacro'),
                           'robot:=mine', 'use_fake_hardware:=true'], capture_output=True, text=True, env=ws_env, check=True).stdout
    (tmp / 'rsp.yaml').write_text(yaml.safe_dump({'robot_state_publisher': {'ros__parameters': {'robot_description': urdf}}}))
    procs = [subprocess.Popen(['ros2', 'run', 'robot_state_publisher', 'robot_state_publisher', '--ros-args',
                               '--params-file', str(tmp / 'rsp.yaml')], env=ws_env, stdout=subprocess.DEVNULL,
                              stderr=subprocess.DEVNULL, start_new_session=True)]
    rclpy.init()
    w = World(name, spec)
    if spec.get('external'):
        w.write_virtual_world(tmp / 'virtual_world.yaml')
        print(f'  --external: start these now (same ROS_DOMAIN_ID, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST):\n'
              f'    python3 tools/dev/virtual_detect.py --world {tmp}/virtual_world.yaml\n'
              f'    python3 tools/dev/manual_executor.py --auto 3\n  waiting for virtual_detect ...', flush=True)
    ex = MultiThreadedExecutor(num_threads=12)
    ex.add_node(w)
    threading.Thread(target=ex.spin, daemon=True).start()
    while spec.get('external') and w.virtual is None:
        time.sleep(0.2)
    time.sleep(1.0)
    procs.append(subprocess.Popen(['ros2', 'run', 'logicat_mission', 'mission_node', '--ros-args', '--params-file',
                                   str(REPO / 'logicat_mission/config/mission.yaml'), '--params-file',
                                   str(tmp / 'overrides.yaml')], env=ws_env, stdout=open(tmp / 'mission.log', 'w'),
                                  stderr=subprocess.STDOUT, start_new_session=True))
    print(f'\n===== {name} (log {tmp}/mission.log)', flush=True)
    if spec.get('seed') is not None:
        describe(spec)
    result = dict(name=name, ok=False)
    try:
        end = time.time() + 30
        while (w.hw is None or w.hw.state != HwState.IDLE) and time.time() < end:
            time.sleep(0.2)
        time.sleep(1.0)
        if not w.hw_start.wait_for_service(timeout_sec=10.0):
            print('[FAIL] /hw/start not available')
            return result
        f = w.hw_start.call_async(Trigger.Request())
        while not f.done():
            time.sleep(0.05)
        print(f'  /hw/start: {f.result().success} {f.result().message}', flush=True)
        end = time.time() + timeout
        while time.time() < end:
            m = w.mission
            if m and (m.state == MissionState.DONE or (m.state == MissionState.FAULT and not m.recoverable)):
                break
            time.sleep(0.2)
        m = w.mission
        placed = sum(o['state'] == 'placed' for o in w.objects.values())
        with w.lock:
            x, y, _ = w.pose
        home = spec.get('start', (0.30, 0.30, 0.0))
        at_home = math.hypot(x - home[0], y - home[1]) < 0.1
        bumps = len(w.bumped)
        result['arm_out'] = w.arm_out
        result['box_holds'] = w.box_holds
        swept = sum(rec for _, rec in w.bumped)   # recorded ones (finding 4: room to turn)
        result.update(ok=bool(m and m.state == MissionState.DONE and placed == spec.get('expect_placed', 3) and at_home
                              and not w.arm_out), placed=placed,
                      state=STATES.get(m.state, '?') if m else '?', home=at_home, bumps=bumps, swept=swept,
                      rows=list(w.events), actions=list(w.actions))
        print(f'  rows: {" ".join(w.events)}')
        if w.actions:
            print(f'  actions: {" ".join(a[4:] for a in w.actions)}')
        print(f'  final {result["state"]}, placed {placed}/3, back home {at_home}, drove into {bumps} '
              f'object(s) ({swept} recorded), line "{m.state_line if m else ""}"', flush=True)
        if w.arm_out:
            print(f'  !! {w.arm_out} drive steps with the arm off its travel pose (issue #29)', flush=True)
        if hold:   # keep the world (and the viewer's picture) until Ctrl+C
            print('  --hold: world kept running, Ctrl+C to stop', flush=True)
            try:
                while True:
                    time.sleep(1.0)
            except KeyboardInterrupt:
                pass
        return result
    finally:
        for p in procs:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
        for p in procs:
            try:
                p.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        ex.shutdown()
        w.destroy_node()
        rclpy.try_shutdown()


# An object wedged in the only corridor to the bins: the mission ends in F42 (route blocked, no countermeasure yet).
# Such layouts will not be given; kept to reproduce F42.
# 2026-12-11 rules: boxes may appear while driving (p3_dynamic) and may be gone (p3_boxes_moved) -> both are given now.
NOT_PROVIDED = ('corridor', 'swap', 'dynamic')
# 'all' runs the team maze only (arena_p3); the rectangle mazes and the scanned arena stay for debugging.
DEFAULT = ('p3', 'p3_hidden', 'p3_miss')
EXPECT = {'p3_miss_all': ('C8',), 'p3_dynamic': ('K14',), 'p3_miss': ('C8',), 'p3_hidden': ('E1',),'corridor': ('P9', 'S12', 'X1'), 'hidden': ('E1',), 'dynamic': ('K14',), 'miss': ('C8',), 'swap': ('X1', 'P9', 'S12')}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', default='all', choices=['all', *WORLDS, 'p3_random'])   # 'all' leaves out NOT_PROVIDED
    ap.add_argument('--timeout', type=float, default=600.0)
    ap.add_argument('--seed', type=int, default=None, help='p3_random layout (default: a new random seed, printed)')
    ap.add_argument('--hold', action='store_true', help='keep the world running after the end until Ctrl+C')
    ap.add_argument('--external', action='store_true',
                    help='no /detect, /execute_pick, /execute_place here: tools/dev/virtual_detect.py and '
                         'manual_executor.py --auto (the real-robot dwell test) serve them')
    ap.add_argument('--why-tags', action='store_true', help='print why a bin tag within 0.8 m was not read')
    ap.add_argument('--bin-check-distance', type=float, default=None,
                    help='override target_planner.bin_check_distance [m] (default: mission.yaml)')
    ap.add_argument('--bin-jitter', type=float, default=0.0,
                    help='p3_random: move each bin up to this far along the wall (m); the mission keeps the configured places')
    ap.add_argument('--no-route', action='store_true',
                    help='no route viewpoints, as config/mission.yaml: straight to the bins first, then the objects')
    ap.add_argument('--no-turn-room', action='store_true',
                    help='turn_clearance.enabled false: plan without making room to turn first (to compare)')
    ap.add_argument('--no-approach-turn', action='store_true',
                    help='target_planner.approach_turn_deg 0: approach headings not turned to fit the map (to compare)')
    ap.add_argument('--boxes', type=int, default=5, help='p3_random: boxes in the map (0-5, default 5)')
    ap.add_argument('--boxes-gone', type=int, default=0, help='p3_random: of them, not there at the start')
    ap.add_argument('--boxes-new', type=int, default=0, help='p3_random: more boxes standing, not in the map')
    ap.add_argument('--box-vanish', action='store_true', help='p3_random: a map box near the path goes on the 3rd drive')
    ap.add_argument('--box-appear', nargs='?', const='ahead', choices=['ahead', 'narrow'], default=None,
                    help='p3_random: a box appears across the path while driving (ahead: 0.45 m ahead, narrow: where '
                         'the way is narrowest)')
    ap.add_argument('--box-clear-after', type=float, default=0.0,
                    help='the box that appeared is taken away this many s later (0: it stays)')
    ap.add_argument('--param', action='append', metavar='KEY=VALUE',
                    help='set a planning_master parameter, e.g. search.scan_at_start=true (repeatable)')
    a = ap.parse_args()
    env = dict(os.environ, ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID', '88'), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    os.environ.update(ROS_DOMAIN_ID=env['ROS_DOMAIN_ID'], ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    opts = dict(external=a.external, why_tags=a.why_tags, bin_check_distance=a.bin_check_distance, no_turn_room=a.no_turn_room, no_route=a.no_route,
                no_approach_turn=a.no_approach_turn, param=a.param)
    if a.scenario == 'p3_random':
        import random
        seed = a.seed if a.seed is not None else random.randrange(10000)
        spec = _p3_random(seed, a.boxes, a.boxes_gone, a.boxes_new)
        if a.box_vanish:
            spec['vanish'] = True
        if a.box_appear:
            spec['dynamic'] = a.box_appear
        if a.box_clear_after > 0:
            spec['dynamic_clear'] = a.box_clear_after
        if a.bin_jitter > 0:   # bins moved along the wall; the mission keeps the configured places (bins_config)
            rng = random.Random(seed + 1)
            spec['bins_config'] = spec['bins']
            spec['bins'] = [(b[0], b[1], b[2], b[3] + rng.uniform(-a.bin_jitter, a.bin_jitter), *b[4:]) for b in spec['bins']]
            print('  bins moved along the wall by ' + ', '.join('%+.2f' % (n[3] - o[3]) for n, o in
                                                              zip(spec['bins'], spec['bins_config'])) + ' m')
        results = [run('p3_random', a.timeout, env, dict(spec, **opts), a.hold)]
    else:
        names = list(DEFAULT) if a.scenario == 'all' else [a.scenario]
        results = [run(n, a.timeout, env, dict(WORLDS[n], **opts), a.hold) for n in names]
    print('\n===== summary')
    fails = 0
    for r in results:
        want = EXPECT.get(r['name'])
        rows_ok = not want or any(x in r.get('rows', []) for x in want)
        ok = r['ok'] and rows_ok
        fails += not ok
        print(f'{"PASS" if ok else "FAIL"} {r["name"]}: {r.get("state")}, placed {r.get("placed")}/3, home {r.get("home")}, '
              f'drove into {r.get("bumps")} ({r.get("swept")} recorded), held at a box {r.get("box_holds")} steps' +
              ('' if rows_ok else f', expected one of rows {want}'))
    return 1 if fails else 0


if __name__ == '__main__':
    sys.exit(main())
