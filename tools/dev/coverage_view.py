#!/usr/bin/env python3
"""RViz view of the mission's search: seen floor and frontier cells from /coverage.

/coverage (planning_master, mission.yaml coverage.topic): walls 100, floor seen by the wrist camera 0, not seen -1.
Frontier cell = not seen, with a seen 4-neighbour (the rule of CoverageGrid::next_frontier). Published as markers:
    /coverage_view/markers   seen floor (green, transparent), frontier cells (red)

    python3 src/tools/dev/coverage_view.py
"""
import sys

import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


class CoverageView(Node):
    def __init__(self):
        super().__init__('coverage_view')
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/coverage_view/markers', latched)
        self.create_subscription(OccupancyGrid, '/coverage', self.on_coverage, latched)
        self.get_logger().info('coverage_view: /coverage -> /coverage_view/markers')

    def cells(self, ns, mask, info, z, colour, i):
        m = Marker(ns=ns, id=i, type=Marker.CUBE_LIST, action=Marker.ADD)
        m.header.frame_id = 'map'
        r = info.resolution
        m.pose.orientation.w = 1.0
        m.scale.x, m.scale.y, m.scale.z = r, r, 0.005
        m.color = colour
        ys, xs = np.nonzero(mask)
        ox, oy = info.origin.position.x, info.origin.position.y   # origin yaw assumed 0 (Cartographer, sim)
        m.points = [Point(x=ox + (x + 0.5) * r, y=oy + (y + 0.5) * r, z=z) for x, y in zip(xs.tolist(), ys.tolist())]
        return m

    def on_coverage(self, msg):
        g = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        seen = g == 0
        unseen = g == -1
        near_seen = np.zeros_like(seen)
        near_seen[1:, :] |= seen[:-1, :]
        near_seen[:-1, :] |= seen[1:, :]
        near_seen[:, 1:] |= seen[:, :-1]
        near_seen[:, :-1] |= seen[:, 1:]
        frontier = unseen & near_seen
        self.pub.publish(MarkerArray(markers=[
            self.cells('seen', seen, msg.info, 0.002, ColorRGBA(r=0.2, g=0.8, b=0.3, a=0.35), 0),
            self.cells('frontier', frontier, msg.info, 0.006, ColorRGBA(r=1.0, g=0.15, b=0.15, a=0.9), 1)]))


def main():
    rclpy.init(args=sys.argv)
    node = CoverageView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
