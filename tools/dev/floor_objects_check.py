#!/usr/bin/env python3
"""Check the floor-object costmap layer with a fake /floor_objects/obstacles cloud (nothing moves).

Publishes the given objects as target_planner would (docs/state-machine-design.md 4.1, 4.7): sensor_msgs/
PointCloud2 in map, the whole current list each time, --rate Hz with the current stamp. Each object is its centre
plus a ring of 8 points of radius --size at z = 0. After --hold s it reads /global_costmap/costmap and
/local_costmap/costmap and prints the cost (0-100) at each object and --probe m beside it (+x, inflation).
Then it drops the first --drop objects from the list (picked, or now the target), keeps publishing the rest for
--hold s and reads again: a dropped object should go once a LiDAR beam has passed over it (nav2.yaml
floor_objects_layer: scan_clearing), the others must stay.

  floor_objects_check.py X1,Y1 [X2,Y2 ...] [--drop 1] [--hold 4] [--rate 2] [--size 0.03] [--csv FILE]
Real robot (domain 31): only the costmaps change; after the test the remaining marks clear as the robot looks at
them, or with: ros2 service call /global_costmap/clear_entirely_global_costmap nav2_msgs/srv/ClearEntireCostmap
"{plugins: [floor_objects_layer]}" (and the same for local_costmap). That call also blanks the global costmap's
walls until the next /map arrives (Cartographer republishes it; a saved map from map_server does not).
Not during a mission: target_planner's real list would be mixed with the fake one.
"""
import argparse
import math
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('objects', nargs='+', help='X,Y in map [m]')
    ap.add_argument('--drop', type=int, default=1)
    ap.add_argument('--hold', type=float, default=4.0)
    ap.add_argument('--rate', type=float, default=2.0)
    ap.add_argument('--size', type=float, default=0.03)
    ap.add_argument('--probe', type=float, default=0.15)
    ap.add_argument('--topic', default='/floor_objects/obstacles')
    ap.add_argument('--csv')
    a = ap.parse_args()
    objs = [tuple(float(v) for v in o.split(',')) for o in a.objects]

    rclpy.init()
    node = rclpy.create_node('floor_objects_check')
    pub = node.create_publisher(PointCloud2, a.topic, 10)
    tf = Buffer()
    TransformListener(tf, node)
    grids = {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for name in ('global_costmap', 'local_costmap'):
        node.create_subscription(OccupancyGrid, f'/{name}/costmap', lambda m, n=name: grids.__setitem__(n, m), qos)
    current = list(objs)

    def publish():
        pts = []
        for x, y in current:
            pts.append((x, y, 0.0))
            pts += [(x + a.size * math.cos(k * math.pi / 4), y + a.size * math.sin(k * math.pi / 4), 0.0)
                    for k in range(8)]
        header = Header(frame_id='map', stamp=node.get_clock().now().to_msg())
        pub.publish(point_cloud2.create_cloud_xyz32(header, pts))

    node.create_timer(1.0 / a.rate, publish)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)

    def cost_at(name, x, y):
        g = grids.get(name)
        if g is None:
            return None
        if g.header.frame_id != 'map':
            try:
                t = tf.lookup_transform(g.header.frame_id, 'map', rclpy.time.Time()).transform
            except Exception:  # noqa: BLE001
                return None
            q = t.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            x, y = (t.translation.x + x * math.cos(yaw) - y * math.sin(yaw),
                    t.translation.y + x * math.sin(yaw) + y * math.cos(yaw))
        i = int((x - g.info.origin.position.x) / g.info.resolution)
        j = int((y - g.info.origin.position.y) / g.info.resolution)
        if not (0 <= i < g.info.width and 0 <= j < g.info.height):
            return 'out'
        return g.data[j * g.info.width + i]

    def report(stage):
        rows = []
        for k, (x, y) in enumerate(objs):
            listed = (x, y) in current
            vals = {n: (cost_at(n, x, y), cost_at(n, x + a.probe, y)) for n in ('global_costmap', 'local_costmap')}
            print(f'  {stage} 물체{k + 1} ({x:+.2f}, {y:+.2f}) {"목록에 있음" if listed else "목록에서 뺌"}: '
                  + ', '.join(f'{n.split("_")[0]} {c}/{p}' for n, (c, p) in vals.items())
                  + f'  (물체 칸/+{a.probe:.2f} m 옆)')
            rows.append((stage, k + 1, x, y, listed, *[v for pair in vals.values() for v in pair]))
        return rows

    print(f'{len(objs)}개 물체를 {a.topic}에 {a.rate:g} Hz로 보냄, {a.hold:g} s 뒤 비용 지도 확인')
    spin(a.hold)
    rows = report('표시')
    current = objs[a.drop:]
    print(f'처음 {a.drop}개를 목록에서 뺌 (나머지 {len(current)}개 계속 보냄), {a.hold:g} s 뒤 다시 확인')
    spin(a.hold)
    rows += report('뺀 뒤')
    if a.csv:
        with open(a.csv, 'a') as f:
            for r in rows:
                f.write(','.join(str(v) for v in (f'{time.time():.2f}', *r)) + '\n')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
