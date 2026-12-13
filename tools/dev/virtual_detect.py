#!/usr/bin/env python3
"""Virtual /detect server for real-robot state machine tests: no camera, results made up from a virtual world.

The robot drives for real (Nav2, real map, real TF); what the wrist camera "sees" comes from a YAML list of virtual
objects and bin tags in the map frame. Each stationary goal dwells --dwell seconds (default 3: "looked at it for 3 s"), then
returns every virtual object / tag inside the colour image of the real camera pose (map -> camera_color_optical_frame),
with the floor plane from the same TF. Walls do not hide anything (there is no wall model here).

Picks and places come from tools/dev/manual_executor.py (--auto 3 for the same dwell): on a successful pick the
virtual object nearest to the pick pose is taken off the floor; a successful "floor" place puts it back there.

    python3 src/tools/dev/virtual_detect.py --world src/tools/dev/virtual_world.example.yaml [--dwell 3]
    python3 src/tools/dev/manual_executor.py --auto 3
    ros2 launch logicat_mission real.launch.py start_executor:=false start_detect:=false \\
        maze:="<maze.yaml> $PWD/src/tools/dev/manual_mission.yaml"

World YAML (map frame, m / deg):
    objects: [{cls: can|bottle|carton, x, y, posture: standing|lying, yaw: 0, h: 0.12}]
    bins:    [{tag: 30, x, y, yaw: 90}]   # bin centre, yaw = direction the robot faces when placing
"""
import argparse
import json
import math
import sys
import threading
import time

import rclpy
import yaml
from geometry_msgs.msg import Point
from logicat_interfaces.action import Detect
from logicat_interfaces.msg import Detection, FaultCode
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

CAMERA = 'camera_color_optical_frame'
HFOV, VFOV = math.radians(34.5), math.radians(21.0)   # half angles of the D435 colour image
POSTURE = {'standing': 1, 'lying': 2}
TAG_Z = 0.083            # tag face centre height [m]
TAG_RANGE = 0.6          # tags are read only from the front, this close
BIN_DEPTH = 0.2


def rot(q, v, inverse=False):
    w, x, y, z = q.w, (-q.x if inverse else q.x), (-q.y if inverse else q.y), (-q.z if inverse else q.z)
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class VirtualDetect(Node):
    def __init__(self, a):
        super().__init__('virtual_detect')
        self.a = a
        w = yaml.safe_load(open(a.world)) or {}
        self.objects = [dict(cls=o['cls'], x=float(o['x']), y=float(o['y']), h=float(o.get('h', 0.12)),
                             posture=POSTURE[o.get('posture', 'standing')], yaw=math.radians(o.get('yaw', 0.0)),
                             state='floor') for o in w.get('objects', [])]
        self.bins = [dict(tag=int(b['tag']), x=float(b['x']), y=float(b['y']), yaw=math.radians(b.get('yaw', 90.0)))
                     for b in w.get('bins', [])]
        self.lock = threading.Lock()
        self.tf = Buffer()
        TransformListener(self.tf, self)
        cb = ReentrantCallbackGroup()
        self.create_subscription(String, '/manual_executor/result', self.on_result, 10, callback_group=cb)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.world_pub = self.create_publisher(String, '/virtual_detect/world', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/virtual_detect/markers', latched)   # RViz
        ActionServer(self, Detect, 'detect', execute_callback=self.detect, goal_callback=lambda _: GoalResponse.ACCEPT,
                     cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        self.publish_world()
        self.get_logger().info(f'virtual /detect ready: {len(self.objects)} objects, {len(self.bins)} bin tags, '
                               f'dwell {a.dwell:.1f} s ({a.world})')

    def publish_world(self):
        with self.lock:
            d = dict(objects=[dict(cls=o['cls'], x=o['x'], y=o['y'], state=o['state']) for o in self.objects],
                     bins=[dict(tag=b['tag'], x=b['x'], y=b['y']) for b in self.bins])
        self.world_pub.publish(String(data=json.dumps(d)))
        colour = dict(can=(0.8, 0.8, 0.85), bottle=(0.3, 0.6, 1.0), carton=(0.9, 0.7, 0.3))
        ma = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for i, o in enumerate(d['objects']):
            if o['state'] != 'floor':
                continue
            h = self.objects[i]['h']
            m = Marker(ns='objects', id=i, type=Marker.CYLINDER, action=Marker.ADD)
            m.header.frame_id = 'map'
            m.pose.position.x, m.pose.position.y, m.pose.position.z = o['x'], o['y'], h / 2
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = 0.066, 0.066, h
            r, g, b = colour.get(o['cls'], (1.0, 1.0, 1.0))
            m.color = ColorRGBA(r=r, g=g, b=b, a=0.9)
            t = Marker(ns='labels', id=i, type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, text=o['cls'])
            t.header.frame_id = 'map'
            t.pose.position.x, t.pose.position.y, t.pose.position.z = o['x'], o['y'], h + 0.06
            t.pose.orientation.w, t.scale.z = 1.0, 0.06
            t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            ma.markers += [m, t]
        for b in self.bins:
            m = Marker(ns='bins', id=b['tag'], type=Marker.CUBE, action=Marker.ADD)
            m.header.frame_id = 'map'
            m.pose.position.x, m.pose.position.y, m.pose.position.z = b['x'], b['y'], 0.1
            m.pose.orientation.z, m.pose.orientation.w = math.sin(b['yaw'] / 2), math.cos(b['yaw'] / 2)
            m.scale.x, m.scale.y, m.scale.z = BIN_DEPTH, 0.2, 0.2
            m.color = ColorRGBA(r=0.2, g=0.8, b=0.3, a=0.35)
            t = Marker(ns='bin_labels', id=b['tag'], type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, text=f'tag {b["tag"]}')
            t.header.frame_id = 'map'
            t.pose.position.x, t.pose.position.y, t.pose.position.z = b['x'], b['y'], 0.26
            t.pose.orientation.w, t.scale.z = 1.0, 0.06
            t.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            ma.markers += [m, t]
        self.marker_pub.publish(ma)

    def lookup(self, target, source):
        try:
            return self.tf.lookup_transform(target, source, rclpy.time.Time())
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'no TF {target} <- {source}: {e}')
            return None

    def on_result(self, msg):
        """manual_executor answered: a successful pick takes the nearest object, a floor place puts it back."""
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if d.get('key') != 'ok':
            return
        tf = self.lookup('map', d.get('frame') or 'base_link')
        if tf is None:
            return
        q, t = tf.transform.rotation, tf.transform.translation
        p = rot(q, (d['x'], d['y'], 0.0))
        x, y = t.x + p[0], t.y + p[1]
        with self.lock:
            if d['kind'] == 'pick':
                cand = [o for o in self.objects if o['state'] == 'floor']
                if not cand:
                    return
                o = min(cand, key=lambda o: math.hypot(o['x'] - x, o['y'] - y))
                o['state'] = 'held'
                self.get_logger().info(f'picked {o["cls"]} at ({o["x"]:.2f}, {o["y"]:.2f}), '
                                       f'{math.hypot(o["x"] - x, o["y"] - y):.2f} m from the pick pose')
            else:
                for o in self.objects:
                    if o['state'] == 'held':
                        near_bin = any(math.hypot(b['x'] - x, b['y'] - y) < 0.3 for b in self.bins)
                        o.update(state='placed' if near_bin else 'floor',
                                 **({} if near_bin else dict(x=x, y=y)))
                        self.get_logger().info(f'placed {o["cls"]} {"in a bin" if near_bin else "on the floor"}')
        self.publish_world()

    def in_image(self, q, t, x, y, z):
        p = rot(q, (x - t.x, y - t.y, z - t.z), inverse=True)
        if p[2] <= 0.05 or abs(math.atan2(p[0], p[2])) > HFOV or abs(math.atan2(p[1], p[2])) > VFOV:
            return None
        return p

    def detect(self, gh):
        res = Detect.Result()
        res.fault = FaultCode()
        # The mission's views while driving ask for 1 frame at 1 Hz (search.drive_detect_rate): answer those at once
        # so the seen floor grows as the robot moves; stationary looks (search, pick re-check) dwell.
        dwell = self.a.drive_dwell if gh.request.frames == 1 else self.a.dwell
        t0 = time.monotonic()
        while time.monotonic() - t0 < dwell:
            if gh.is_cancel_requested:
                gh.canceled()
                return res
            time.sleep(0.05)
        tf = self.lookup('map', CAMERA)
        if tf is None:
            res.fault = FaultCode(code='H03', detail='virtual detect: no camera TF')
            gh.succeed()
            return res
        q, t = tf.transform.rotation, tf.transform.translation
        res.header.frame_id, res.header.stamp = CAMERA, self.get_clock().now().to_msg()
        n = rot(q, (0.0, 0.0, 1.0), inverse=True)
        res.floor_plane = [float(n[0]), float(n[1]), float(n[2]), float(t.z)]
        res.floor_valid = True
        fwd = rot(q, (0.0, 0.0, 1.0))
        heading = math.atan2(fwd[1], fwd[0])
        seen = []
        with self.lock:
            for o in self.objects:
                p = self.in_image(q, t, o['x'], o['y'], 0.0) if o['state'] == 'floor' else None
                if p is None:
                    continue
                yaw = 0.0
                if o['posture'] == POSTURE['lying']:   # long axis from the camera heading, (-90, 90]
                    yaw = wrap(o['yaw'] - heading)
                    yaw = yaw - math.pi if yaw > math.pi / 2 else yaw + math.pi if yaw <= -math.pi / 2 else yaw
                res.detections.append(Detection(object_class=o['cls'], position=Point(x=p[0], y=p[1], z=p[2]),
                                                posture=o['posture'], yaw=float(yaw), height=o['h'], confidence=0.9))
                seen.append(o['cls'])
        if gh.request.detect_bins:
            for b in self.bins:
                tx, ty = b['x'] - (BIN_DEPTH / 2) * math.cos(b['yaw']), b['y'] - (BIN_DEPTH / 2) * math.sin(b['yaw'])
                to_tag = math.atan2(ty - t.y, tx - t.x)
                if (self.in_image(q, t, tx, ty, TAG_Z) is None or math.hypot(tx - t.x, ty - t.y) > TAG_RANGE
                        or abs(wrap(to_tag - heading)) > math.radians(15) or abs(wrap(to_tag - b['yaw'])) > math.radians(25)):
                    continue
                pf = rot(q, (tx - t.x, ty - t.y, -t.z), inverse=True)   # floor point below the tag
                res.detections.append(Detection(object_class='bin_tag', tag_id=b['tag'],
                                                position=Point(x=pf[0], y=pf[1], z=pf[2]), confidence=0.9))
                seen.append(f'tag {b["tag"]}')
        self.get_logger().info(f'detect (bins {gh.request.detect_bins}) at ({t.x:.2f}, {t.y:.2f}) heading '
                               f'{math.degrees(heading):.0f} deg: {", ".join(seen) or "nothing"}')
        gh.succeed()
        return res


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', required=True, help='virtual objects and bin tags (map frame)')
    ap.add_argument('--dwell', type=float, default=3.0, help='seconds each /detect goal takes')
    ap.add_argument('--drive-dwell', type=float, default=0.1,
                    help='seconds for the 1-frame views the mission takes while driving')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = VirtualDetect(args)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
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
