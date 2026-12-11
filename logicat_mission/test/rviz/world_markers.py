#!/usr/bin/env python3
"""/world/objects (JSON from mission_flow_world.py) -> /virtual_detect/markers (RViz, map frame)."""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import numpy as np
from geometry_msgs.msg import Point
from logicat_interfaces.msg import TrackGoal
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

COLORS = {'can': (0.9, 0.1, 0.1), 'bottle': (0.1, 0.5, 1.0), 'plastic': (0.1, 0.5, 1.0),
          'carton': (0.9, 0.8, 0.1), 'paper': (0.9, 0.8, 0.1)}


def quat_z(deg):
    a = math.radians(deg) / 2
    return math.sin(a), math.cos(a)


class Bridge(Node):
    def __init__(self):
        super().__init__('world_markers')
        self.pub = self.create_publisher(MarkerArray, '/virtual_detect/markers', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/world/objects', self.cb, 10)
        # frontier (planning_master computes it but does not publish it): seen free cells of /coverage next to unseen
        # ones that the map calls free, as in CoverageGrid::next_frontier
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map = None
        self.pub_frontier = self.create_publisher(MarkerArray, '/sim/frontier', latched)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m), latched)
        self.create_subscription(OccupancyGrid, '/coverage', self.on_coverage, latched)
        # target path: planning_master sends it only inside /track/goal (TrackGoal.path); republished for RViz
        self.pub_path = self.create_publisher(Path, '/sim/target_path', latched)
        self.create_subscription(TrackGoal, '/track/goal', self.on_track, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

    def on_track(self, g):
        if g.path.poses:
            self.pub_path.publish(g.path)

    def on_coverage(self, cov):
        w, h = cov.info.width, cov.info.height
        c = np.asarray(cov.data, np.int16).reshape(h, w)
        free_map = np.ones_like(c, bool)
        if self.map is not None and (self.map.info.width, self.map.info.height) == (w, h):
            mp = np.asarray(self.map.data, np.int16).reshape(h, w)
            free_map = (mp >= 0) & (mp < 50)
        unseen = (c < 0) & free_map
        near = np.zeros_like(unseen)
        near[1:, :] |= unseen[:-1, :]
        near[:-1, :] |= unseen[1:, :]
        near[:, 1:] |= unseen[:, :-1]
        near[:, :-1] |= unseen[:, 1:]
        ys, xs = np.nonzero((c == 0) & near)
        m = Marker()
        m.header.frame_id = cov.header.frame_id or 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = 'frontier', 0, Marker.CUBE_LIST, Marker.ADD
        r = cov.info.resolution
        m.scale.x = m.scale.y = float(r)
        m.scale.z = 0.01
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.0, 1.0, 1.0
        m.pose.orientation.w = 1.0
        ox, oy = cov.info.origin.position.x, cov.info.origin.position.y
        m.points = [Point(x=float(ox + (x + 0.5) * r), y=float(oy + (y + 0.5) * r), z=0.02) for x, y in zip(xs, ys)]
        arr = MarkerArray()
        arr.markers.append(m)
        self.pub_frontier.publish(arr)

    def mk(self, ns, i, typ, x, y, z, sx, sy, sz, rgb, a=1.0, yaw=0.0, pitch_lying=False):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, i, typ, Marker.ADD
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        if pitch_lying:  # cylinder axis along yaw, lying on the floor
            cy, sy_ = math.cos(math.radians(yaw) / 2), math.sin(math.radians(yaw) / 2)
            cp, sp = math.cos(math.pi / 4), math.sin(math.pi / 4)
            m.pose.orientation.w = cy * cp
            m.pose.orientation.x = -sy_ * sp
            m.pose.orientation.y = cy * sp
            m.pose.orientation.z = sy_ * cp
        else:
            m.pose.orientation.z, m.pose.orientation.w = quat_z(yaw)
        m.scale.x, m.scale.y, m.scale.z = float(sx), float(sy), float(sz)
        m.color.r, m.color.g, m.color.b = (float(c) for c in rgb)
        m.color.a = a
        return m

    def cb(self, msg):
        w = json.loads(msg.data)
        ox, oy = w.get('offset', [0.0, 0.0])
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, o in enumerate(w.get('objects', [])):
            rgb = COLORS.get(o['cls'], (0.8, 0.8, 0.8))
            h = o.get('h', 0.12)
            state = str(o.get('state', ''))
            gone = state.lower() in ('placed', 'held', 'picked', 'carried')
            x, y = o['x'] + ox, o['y'] + oy
            lying = o.get('posture') in (2, 'lying')
            if lying:
                m = self.mk('objects', i, Marker.CYLINDER, x, y, 0.03, 0.06, 0.06, h, rgb,
                            0.3 if gone else 1.0, o.get('yaw', 0.0), True)
            else:
                m = self.mk('objects', i, Marker.CYLINDER, x, y, h / 2, 0.06, 0.06, h, rgb, 0.3 if gone else 1.0)
            arr.markers.append(m)
            t = self.mk('labels', i, Marker.TEXT_VIEW_FACING, x + 0.10, y, h + 0.02, 0, 0, 0.06, rgb)
            t.text = o['cls']
            arr.markers.append(t)
        bw, bd = w.get('bin_size', [0.2, 0.2])
        for i, b in enumerate(w.get('bins', [])):
            rgb = COLORS.get(b['cls'], (0.6, 0.6, 0.6))
            x, y = b['x'] + ox, b['y'] + oy
            arr.markers.append(self.mk('bins', i, Marker.CUBE, x, y, 0.05, bw, bd, 0.1, rgb, 0.5, b.get('yaw', 0.0)))
            t = self.mk('bin_labels', i, Marker.TEXT_VIEW_FACING, x + 0.17, y, 0.12, 0, 0, 0.06, rgb)
            t.text = b['cls']
            arr.markers.append(t)
        for i, bx in enumerate(w.get('boxes', [])):
            if len(bx) >= 4:  # (x0, y0, x1, y1)
                x0, y0, x1, y1 = bx[:4]
                arr.markers.append(self.mk('boxes', i, Marker.CUBE, (x0 + x1) / 2 + ox, (y0 + y1) / 2 + oy, 0.1,
                                           abs(x1 - x0), abs(y1 - y0), 0.2, (0.6, 0.4, 0.2), 0.8))
        self.pub.publish(arr)


def main():
    rclpy.init()
    rclpy.spin(Bridge())


if __name__ == '__main__':
    main()
