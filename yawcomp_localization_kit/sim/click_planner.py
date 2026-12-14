#!/usr/bin/env python3
"""Stand-in planner for the kit simulation: RViz "2D Goal Pose" -> path on the map -> control_master.

  in : /goal_pose (RViz 2D Goal Pose), /map, TF map -> base_footprint (our AMCL + imu_odom), /track/status
  out: /track/goal (logicat_interfaces/TrackGoal NORMAL, or REVERSE with --reverse) -> control_master.
       precise_end (default): stop within 0.02 m and turn to the clicked arrow; --loose: the team NORMAL
       tolerance (0.25 m, the mission's default for plain driving)
       /sim/plan (the path sent), /sim/est_path (where localization thinks the robot went, map frame)
The path: A* on the map, kept --clearance from the walls (cell centres: 0.21 = half width 0.16 + half a 5 cm cell +
2.5 cm), pushed further from them up to --prefer, then shortened by straight lines that keep --prefer. control_master resamples it to 1 cm itself.
This is only for trying the controller and localization in the simulation, not the team planner.
"""
import argparse
import heapq
import math
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from logicat_interfaces.msg import TrackGoal, TrackStatus
from nav_msgs.msg import OccupancyGrid, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy.ndimage import distance_transform_edt
from tf2_ros import Buffer, TransformListener

STATUS = {0: 'RUNNING', 1: 'SUCCEEDED', 2: 'FAILED', 3: 'CANCELED'}


class ClickPlanner(Node):
    def __init__(self, a):
        super().__init__('click_planner')
        self.a = a
        self.dist = None
        self.goal_id = 0
        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        status_qos = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.create_subscription(TrackStatus, '/track/status', self.on_status, status_qos)
        self.pub_goal = self.create_publisher(TrackGoal, '/track/goal', reliable)
        self.pub_plan = self.create_publisher(NavPath, '/sim/plan', latched)
        self.pub_est = self.create_publisher(NavPath, '/sim/est_path', latched)
        self.est = NavPath()
        self.est.header.frame_id = 'map'
        self.create_timer(0.2, self.est_path)
        self.last_status = None

    def on_map(self, m):
        self.info = m.info
        g = np.array(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        self.dist = distance_transform_edt(g < 50) * m.info.resolution     # unknown (-1) counts as free
        self.get_logger().info(f'map {m.info.width} x {m.info.height}, clearance {self.a.clearance} m: '
                               'click "2D Goal Pose" in RViz')

    def pose(self):
        tr = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        q = tr.transform.rotation
        return (tr.transform.translation.x, tr.transform.translation.y,
                math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z))

    def est_path(self):
        try:
            x, y, yaw = self.pose()
        except Exception:
            return
        poses = self.est.poses
        if not poses or math.hypot(poses[-1].pose.position.x - x, poses[-1].pose.position.y - y) > 0.01:
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.header.stamp = self.get_clock().now().to_msg()
            p.pose.position.x, p.pose.position.y = x, y
            p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            poses.append(p)
            del poses[:-5000]
        self.est.header.stamp = self.get_clock().now().to_msg()
        self.pub_est.publish(self.est)

    def cell(self, x, y):
        o = self.info.origin.position
        return int((y - o.y) / self.info.resolution), int((x - o.x) / self.info.resolution)

    def xy(self, c):
        o, r = self.info.origin.position, self.info.resolution
        return o.x + (c[1] + 0.5) * r, o.y + (c[0] + 0.5) * r

    def free(self, c):
        h, w = self.dist.shape
        return 0 <= c[0] < h and 0 <= c[1] < w and self.dist[c] >= self.a.clearance

    def astar(self, s, g):
        def cost(c):
            return max(0.0, self.a.prefer - self.dist[c]) * 4.0
        steps = [(di, dj, math.hypot(di, dj)) for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]
        openq, came, best = [(0.0, s)], {s: None}, {s: 0.0}
        while openq:
            _, c = heapq.heappop(openq)
            if c == g:
                out = []
                while c is not None:
                    out.append(c)
                    c = came[c]
                return out[::-1]
            for di, dj, d in steps:
                n = (c[0] + di, c[1] + dj)
                if not self.free(n):
                    continue
                nc = best[c] + d * (1.0 + cost(n))
                if nc < best.get(n, math.inf):
                    best[n], came[n] = nc, c
                    heapq.heappush(openq, (nc + math.hypot(g[0] - n[0], g[1] - n[1]), n))
        return None

    def line_free(self, a, b):
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
        return all(self.dist[(round(a[0] + (b[0] - a[0]) * k / n), round(a[1] + (b[1] - a[1]) * k / n))]
                   >= self.a.prefer for k in range(n + 1))

    def shorten(self, cells):
        out, i = [cells[0]], 0
        while i < len(cells) - 1:
            j = len(cells) - 1
            while j > i + 1 and not self.line_free(cells[i], cells[j]):
                j -= 1
            out.append(cells[j])
            i = j
        return out

    def on_goal(self, m):
        if self.dist is None:
            self.get_logger().warn('no /map yet')
            return
        try:
            x, y, _ = self.pose()
        except Exception as e:
            self.get_logger().warn(f'no robot pose (map -> base_footprint): {e}')
            return
        gx, gy = m.pose.position.x, m.pose.position.y
        s, g = self.cell(x, y), self.cell(gx, gy)
        if not self.free(g):
            self.get_logger().warn(f'goal ({gx:.2f}, {gy:.2f}) is closer than {self.a.clearance} m to a wall')
            return
        turn_r = 0.26 + self.info.resolution / 2     # footprint corner (-0.205, 0.16) turning in place
        if not self.a.loose and self.dist[g] < turn_r:
            self.get_logger().warning(f'goal is {self.dist[g]:.2f} m from a wall cell: the final turn to the clicked '
                                      f'heading may touch it (needs {turn_r:.2f})')
        if not self.free(s):              # robot already near a wall: start from the nearest free cell
            free = np.argwhere(self.dist >= self.a.clearance)
            s = tuple(free[np.argmin(np.hypot(free[:, 0] - s[0], free[:, 1] - s[1]))])
        cells = self.astar(s, g)
        if cells is None:
            self.get_logger().warn('no path to that goal')
            return
        pts = [(x, y)] + [self.xy(c) for c in self.shorten(cells)[1:-1]] + [(gx, gy)]
        dense = [pts[0]]
        for (ax, ay), (bx, by) in zip(pts, pts[1:]):
            n = max(1, int(math.hypot(bx - ax, by - ay) / 0.02))
            dense += [(ax + (bx - ax) * k / n, ay + (by - ay) * k / n) for k in range(1, n + 1)]
        path = NavPath()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for k, (px, py) in enumerate(dense):
            nx, ny = dense[min(k + 1, len(dense) - 1)]
            qx, qy = dense[max(k - 1, 0)] if k == len(dense) - 1 else (px, py)
            h = math.atan2(ny - qy, nx - qx) if (nx, ny) != (qx, qy) else 0.0
            if self.a.reverse:
                h += math.pi
            if k == len(dense) - 1 and not self.a.loose:     # precise_end turns to the last pose's heading
                q = m.pose.orientation
                h = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x, p.pose.position.y = px, py
            p.pose.orientation.z, p.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
            path.poses.append(p)
        self.goal_id += 1
        tg = TrackGoal()
        tg.id = self.goal_id
        tg.mode = TrackGoal.REVERSE if self.a.reverse else TrackGoal.NORMAL
        tg.path = path
        tg.precise_end = not self.a.loose
        self.pub_goal.publish(tg)
        self.pub_plan.publish(path)
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(dense, dense[1:]))
        self.get_logger().info(f'goal {tg.id}: ({x:.2f}, {y:.2f}) -> ({gx:.2f}, {gy:.2f}), path {length:.2f} m, '
                               f'{"REVERSE" if self.a.reverse else "NORMAL"}{"" if self.a.loose else " precise_end"}')

    def on_status(self, m):
        key = (m.id, m.state)
        if key != self.last_status and m.state != TrackStatus.RUNNING:
            extra = f' error {m.error_code} {m.detail}' if m.state == TrackStatus.FAILED else ''
            self.get_logger().info(f'goal {m.id}: {STATUS.get(m.state, m.state)}{extra}')
        self.last_status = key


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--clearance', type=float, default=0.21, help='m from wall cell centres, hard')
    ap.add_argument('--prefer', type=float, default=0.30, help='m from wall cell centres, preferred')
    ap.add_argument('--reverse', action='store_true', help='send REVERSE goals (drive backward)')
    ap.add_argument('--loose', action='store_true', help='no precise_end: team NORMAL tolerance 0.25 m')
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = ClickPlanner(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
