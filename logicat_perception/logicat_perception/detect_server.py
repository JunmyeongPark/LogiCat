"""/detect action server (logicat_interfaces/action/Detect): floor objects + floor plane (+ bin AprilTags) in one
wrist-camera view, camera optical frame.

Per goal: wait for `frames` fresh synced color + aligned-depth pairs (received after the goal arrived), median the
depth per pixel, fit the floor plane (RANSAC), fit cylinders/boxes to what sticks out (floor.py, shape_fit.py),
classify by shape and size (classify.py). With detect_bins, AprilTag 36h11 -> object_class "bin_tag".
classifier:=vlm: the class comes from the model server's VLM (/model/classify, learning/smolvla/model_server.py, the
pick policy's own weights) times the shape likelihood (vlm_classify.py); the posture stays from the shape. If the
server does not answer, the shape rules decide and the log says so.

Faults: H03 no frames (or no camera_info) within `frame_timeout`; F12 no floor plane (floor_valid false).
The result is always returned with succeed(); the mission reads `fault` and `floor_valid`.

    ros2 run logicat_perception detect_server --ros-args -p color_topic:=... -p compressed:=true
"""
import threading
import time
from pathlib import Path

import cv2
import message_filters
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from logicat_interfaces.action import Detect
from logicat_interfaces.msg import Detection, FaultCode
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from logicat_interfaces.srv import ClassifyCrops
from sensor_msgs.msg import CompressedImage as CompressedImageMsg

from . import classify as C
from . import vlm_classify as V
from .floor import DEFAULTS, find_objects
from .tags import find_tags, make_detector

MASK_GRAY = 128


def decode_color_compressed(msg):
    return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)


def decode_depth_compressed(msg):
    """compressedDepth for 16UC1 is a 12-byte config header followed by a 16-bit PNG (values in mm)."""
    return cv2.imdecode(np.frombuffer(msg.data[12:], np.uint8), cv2.IMREAD_UNCHANGED)


def decode_color_raw(msg):
    ch = 1 if msg.encoding in ("mono8",) else 3
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch].reshape(msg.height, msg.width, ch)
    if msg.encoding == "rgb8":
        img = img[..., ::-1]
    return np.ascontiguousarray(img if ch == 3 else cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))


def decode_depth_raw(msg):
    if msg.encoding == "32FC1":
        d = np.frombuffer(msg.data, np.float32).reshape(msg.height, msg.step // 4)[:, :msg.width]
        return np.nan_to_num(d * 1000.0).astype(np.uint16)
    return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width].copy()


def median_depth(depths, min_valid=3):
    """Per-pixel median of the frames; pixels valid in fewer than min_valid frames become 0 (flicker drops out)."""
    D = np.stack(depths).astype(np.float32)
    valid = D > 0
    D[~valid] = np.nan
    with np.errstate(all="ignore"):
        med = np.nan_to_num(np.nanmedian(D, axis=0), nan=0.0)
    med[valid.sum(0) < min(min_valid, len(depths))] = 0
    return med.astype(np.uint16)


def fault(code, detail=""):
    f = FaultCode()
    f.code, f.detail = code, detail
    return f


class DetectServer(Node):
    def __init__(self):
        super().__init__("detect_server")
        p = self.declare_parameter
        # Real robot (robot.launch.py): realsense camera_name 'camera', namespace '' -> /camera/...
        self.color_topic = p("color_topic", "/camera/color/image_raw/compressed").value
        self.depth_topic = p("depth_topic", "/camera/aligned_depth_to_color/image_raw/compressedDepth").value
        self.info_topic = p("info_topic", "/camera/color/camera_info").value
        self.compressed = p("compressed", True).value  # false: raw sensor_msgs/Image topics
        self.frame_id = p("frame_id", "").value  # "" = the color image header's frame_id
        self.jaw_mask_path = p("jaw_mask", "").value  # "" = package wrist_jaw_mask.png, "none" = no mask
        self.default_frames = p("default_frames", 5).value
        # 0 = no timeout (2026-12-09 plan: no timeouts for now): wait until the frames arrive or the goal is canceled
        self.frame_timeout = p("frame_timeout", 0.0).value
        self.sync_slop = p("sync_slop", 0.02).value
        # Colour/depth subscription reliability. best_effort (sensor data) is fine on one machine; over Wi-Fi a
        # compressedDepth message (~56 KB, many UDP fragments) is dropped whole when one fragment is lost: on
        # 2026-12-10 none arrived in 15 s with best_effort, 6.7 Hz with reliable. Real robot over Wi-Fi: reliable.
        self.image_reliability = p("image_reliability", "best_effort").value
        # always: colour/depth subscribed from the start. on_demand: subscribed when a goal arrives and dropped after
        # image_linger s without goals, so the camera sends nothing over Wi-Fi while the robot drives (the realsense
        # compressed publishers send only to subscribers). Consecutive goals (a SEARCH sweep) keep one subscription.
        self.image_subscription = p("image_subscription", "always").value
        if self.image_subscription not in ("always", "on_demand"):
            raise ValueError(f"image_subscription must be 'always' or 'on_demand', not {self.image_subscription!r}")
        self.image_linger = p("image_linger", 5.0).value
        self.min_plane_inliers = p("min_plane_inliers", 0.3).value
        self.min_camera_height = p("min_camera_height", 0.05).value
        self.max_object_height = p("max_object_height", 0.25).value  # taller clusters (bins, walls) are not objects
        # Whole (not edge) clusters with fewer pixels than min_fill x a 4 cm wide object of their height at their range
        # are depth noise, e.g. flying pixels at the jaw edge read as a 17 cm standing bottle at 0.4 m with 450 px
        # (pa10 2026-12-13). 0 = off.
        self.min_fill = p("min_fill", 0.0).value
        # VLM score from which the class size range widens (vlm_classify.size_reject trust; user 2026-12-13 16:4x)
        self.vlm_size_trust = p("vlm_size_trust", 0.6).value
        self.tag_size = p("tag_size", 0.10).value  # m, black square edge. TEMPORARY default: measure the printed tags
        self.tag_ids = list(p("tag_ids", [30, 31, 32]).value)  # empty = any id
        self.fit_args = {k: p(k, v).value for k, v in DEFAULTS.items()}
        self.save_dir = p("save_dir", "").value  # "" = off; else each goal's color/median depth/K go here (tests)
        self.classifier = p("classifier", "shape").value  # shape | vlm (model server /model/classify)
        if self.classifier not in ("shape", "vlm"):
            raise ValueError(f"classifier must be 'shape' or 'vlm', not {self.classifier!r}")
        self.classify_timeout = p("classify_timeout", 10.0).value  # s for one /model/classify call (first ~0.7 s)
        self.classify_client = (self.create_client(ClassifyCrops, p("classify_service", "/model/classify").value,
                                                   callback_group=ReentrantCallbackGroup())
                                if self.classifier == "vlm" else None)
        self.mask_warned = False

        path = self.jaw_mask_path or str(Path(get_package_share_directory("logicat_perception")) / "config" / "wrist_jaw_mask.png")
        self.mask = None
        if path.lower() != "none":
            m = cv2.imread(path, cv2.IMREAD_GRAYSCALE)
            self.mask = m > 0 if m is not None else None
            if self.mask is None:
                self.get_logger().warning(f"jaw mask not loaded: {path}")
        self.detect_tags = make_detector()

        self.lock = threading.Lock()
        self.K = None
        self.want = 0
        self.buf = []
        self.got = threading.Event()

        self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
        self.image_type = CompressedImage if self.compressed else Image
        self.image_qos = self.make_image_qos(self.image_reliability)
        self.sub_lock = threading.Lock()
        self.image_subs = None  # (color, depth, synchronizer) while subscribed
        self.active_goals = 0
        self.last_goal_end = 0.0
        if self.image_subscription == "always":
            self.open_images()
        else:
            self.create_timer(0.5, self.close_idle_images)

        self.server = ActionServer(self, Detect, "detect", execute_callback=self.execute,
                                   goal_callback=lambda g: GoalResponse.ACCEPT,
                                   cancel_callback=lambda g: CancelResponse.ACCEPT,
                                   callback_group=ReentrantCallbackGroup())
        self.get_logger().info(f"/detect ready: color {self.color_topic}, depth {self.depth_topic}, "
                               f"info {self.info_topic}, compressed {self.compressed}, "
                               f"image qos {self.image_reliability}, images {self.image_subscription}"
                               + (f" (linger {self.image_linger:.1f} s)" if self.image_subscription == "on_demand" else "")
                               + ", "
                               f"jaw mask {'on' if self.mask is not None else 'off'}, tag size {self.tag_size} m")

    @staticmethod
    def make_image_qos(reliability):
        """'best_effort' = qos_profile_sensor_data (default), 'reliable' = the same depth, resent fragments."""
        if reliability == "best_effort":
            return qos_profile_sensor_data
        if reliability == "reliable":
            return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=qos_profile_sensor_data.depth,
                              reliability=ReliabilityPolicy.RELIABLE)
        raise ValueError(f"image_reliability must be 'best_effort' or 'reliable', not {reliability!r}")

    def open_images(self):
        """Subscribe colour + depth (synced) if not subscribed yet."""
        with self.sub_lock:
            if self.image_subs is not None:
                return
            c = message_filters.Subscriber(self, self.image_type, self.color_topic, qos_profile=self.image_qos)
            d = message_filters.Subscriber(self, self.image_type, self.depth_topic, qos_profile=self.image_qos)
            sync = message_filters.ApproximateTimeSynchronizer([c, d], queue_size=10, slop=self.sync_slop)
            sync.registerCallback(self.on_pair)
            self.image_subs = (c, d, sync)
        if self.image_subscription == "on_demand":
            self.get_logger().info("camera subscribed")

    def close_idle_images(self):
        """Timer (on_demand): drop the colour/depth subscriptions image_linger s after the last goal."""
        with self.sub_lock:
            if (self.image_subs is None or self.active_goals > 0
                    or time.monotonic() - self.last_goal_end < self.image_linger):
                return
            c, d, _ = self.image_subs
            self.image_subs = None
            self.destroy_subscription(c.sub)
            self.destroy_subscription(d.sub)
        self.get_logger().info("camera unsubscribed (idle)")

    def on_info(self, msg):
        self.K = list(msg.k)

    def on_pair(self, cmsg, dmsg):
        """Callback: only store the synced message pair (decoding and masking run in the goal, not here)."""
        with self.lock:
            if len(self.buf) < self.want:
                self.buf.append((cmsg, dmsg))
                if len(self.buf) >= self.want:
                    self.got.set()

    def decode(self, cmsg, dmsg):
        """Message pair -> (color, depth, header) with the jaw mask applied, or None if it cannot be decoded."""
        try:
            if self.compressed:
                color, depth = decode_color_compressed(cmsg), decode_depth_compressed(dmsg)
            else:
                color, depth = decode_color_raw(cmsg), decode_depth_raw(dmsg)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f"frame decode failed: {e}", throttle_duration_sec=5.0)
            return None
        if color is None or depth is None:
            return None
        if self.mask is not None and self.mask.shape != depth.shape and not self.mask_warned:
            self.mask_warned = True
            self.get_logger().warning(f"jaw mask {self.mask.shape[1]}x{self.mask.shape[0]} does not match depth "
                                      f"{depth.shape[1]}x{depth.shape[0]}: mask not used")
        if self.mask is not None and self.mask.shape == depth.shape:
            depth = depth.copy()
            depth[self.mask] = 0
            color = color.copy()
            color[self.mask[:color.shape[0], :color.shape[1]]] = MASK_GRAY
        return color, depth, cmsg.header

    def capture(self, n, gh=None):
        """Collect n decodable pairs received after the call. frame_timeout 0 = wait until they arrive
        (or the goal is canceled / ROS shuts down). Returns (frames or None, number collected)."""
        frames = []
        start = time.monotonic()
        while len(frames) < n:
            with self.lock:
                self.buf, self.want = [], n - len(frames)
                self.got.clear()
            while not self.got.wait(0.1):
                timed_out = self.frame_timeout > 0 and time.monotonic() - start > self.frame_timeout
                if timed_out or not rclpy.ok() or (gh is not None and gh.is_cancel_requested):
                    with self.lock:
                        got, self.want, self.buf = len(self.buf), 0, []
                    return None, len(frames) + got
            with self.lock:
                pairs, self.want, self.buf = self.buf, 0, []
            for cmsg, dmsg in pairs:
                f = self.decode(cmsg, dmsg)
                if f is not None:
                    frames.append(f)
        return frames[:n], len(frames)

    def execute(self, gh):
        if self.image_subscription == "always":
            return self.run_goal(gh)
        with self.sub_lock:
            self.active_goals += 1
        try:
            self.open_images()
            return self.run_goal(gh)
        finally:
            with self.sub_lock:
                self.active_goals -= 1
                self.last_goal_end = time.monotonic()

    def run_goal(self, gh):
        goal = gh.request
        res = Detect.Result()
        res.fault = fault("")
        res.floor_valid = False
        fb = Detect.Feedback()
        n = int(goal.frames) or int(self.default_frames)
        fb.phase = "capture"
        gh.publish_feedback(fb)
        t0 = time.perf_counter()
        frames, got = self.capture(n, gh)
        if frames is None or self.K is None:
            res.fault = fault("H03", f"{got}/{n} frames" + (f" in {self.frame_timeout:.1f} s" if self.frame_timeout > 0 else " (canceled)")
                              + ("" if self.K is not None else ", no camera_info"))
            self.get_logger().warning(f"detect: {res.fault.detail}")
            gh.succeed()
            return res
        color, _, header = frames[-1]
        depth = median_depth([f[1] for f in frames])
        res.header = header
        if self.frame_id:
            res.header.frame_id = self.frame_id
        K = self.K

        fb.phase = "plane"
        gh.publish_feedback(fb)
        a = _args(self.fit_args)
        save = self._save(color, depth, K, header) if self.save_dir else None
        try:
            objs, (nrm, d, ratio), _ = find_objects(color, depth, K, a, self.mask)
        except Exception as e:  # noqa: BLE001  (too few depth points, degenerate plane)
            res.fault = fault("F12", f"floor fit failed: {e}")
            self.get_logger().warning(f"detect: {res.fault.detail}")
            gh.succeed()
            return res
        for i, o in enumerate(objs):  # one line per fitted cluster, also those dropped as too tall
            x, y, z = o["xyz"]
            self.get_logger().info(
                f"  obj {i}: {o['shape']}, xyz ({x:.3f}, {y:.3f}, {z:.3f}) m, height {o['height']:.3f} m, "
                f"{o['pixels']} px, edge {o['touches_edge']}"
                + (" -> dropped (> max_object_height)" if o["height"] > self.max_object_height else ""))
        if ratio < self.min_plane_inliers or d < self.min_camera_height:
            res.fault = fault("F12", f"floor plane inliers {ratio:.0%}, camera {d:.3f} m above it")
            self.get_logger().warning(f"detect: {res.fault.detail}")
            gh.succeed()
            return res
        res.floor_plane = [float(nrm[0]), float(nrm[1]), float(nrm[2]), float(d)]
        res.floor_valid = True

        fb.phase = "classify"
        gh.publish_feedback(fb)
        objs = [o for o in objs if o["height"] <= self.max_object_height]
        if self.min_fill > 0.0 and K is not None:
            keep = []
            for o in objs:
                r2 = float(np.dot(o["xyz"], o["xyz"]))
                want = self.min_fill * K[0] * K[4] * o["height"] * 0.04 / max(r2, 1e-6)
                if not o["touches_edge"] and o["pixels"] < want:
                    self.get_logger().info(f"  {o['shape']} at {np.sqrt(r2):.2f} m: {o['pixels']} px < {want:.0f} "
                                           "(min_fill) -> dropped as noise")
                    continue
                keep.append(o)
            objs = keep
        vlm = self.vlm_probs(color, objs) if self.classifier == "vlm" and objs else None
        for i, o in enumerate(objs):
            cls, posture, conf = C.classify(o["fit"] if o["shape"] != "unknown shape" else None)
            size_off = False
            if vlm is not None and o["shape"] != "unknown shape":
                c = int(vlm[i].argmax())
                cls, conf = V.CLASSES[c], float(vlm[i][c])
                why = V.size_reject(cls, o["fit"], conf, self.vlm_size_trust)
                if why:   # not a target: a scrap at the jaw edge, a wall box, or a fragment
                    self.get_logger().info(f"  obj {i}: {cls} {conf:.2f} but {why} -> unknown")
                    cls = C.UNKNOWN
                elif conf >= self.vlm_size_trust and V.size_reject(cls, o["fit"]):
                    size_off = True
                    self.get_logger().info(f"  obj {i}: {cls} {conf:.2f} kept by the VLM ({V.size_reject(cls, o['fit'])})")
            det = Detection()
            det.object_class = cls
            det.posture = posture
            det.position = Point(x=float(o["xyz"][0]), y=float(o["xyz"][1]), z=float(o["xyz"][2]))
            det.yaw = float(C.floor_yaw(o["long_axis_camera"], nrm)) if posture == C.POSTURE_LYING else 0.0
            det.height = float(o["height"])
            det.confidence = float(conf)
            det.partial = bool(o["touches_edge"])
            det.size_off = size_off
            det.bbox = [int(v) for v in o["bbox"]]
            det.tag_id = -1
            res.detections.append(det)
        if goal.detect_bins:
            for t in find_tags(color, depth, K, self.tag_size, self.tag_ids, self.detect_tags):
                det = Detection()
                det.object_class = "bin_tag"
                det.posture = C.POSTURE_UNKNOWN
                det.position = Point(x=float(t["xyz"][0]), y=float(t["xyz"][1]), z=float(t["xyz"][2]))
                det.yaw = float(C.floor_yaw(t["normal_cam"], nrm, undirected=False))  # direction the tag faces
                det.height = float(t["xyz"] @ nrm + d)
                det.confidence = 1.0
                det.partial = t["partial"]
                det.tag_id = t["tag_id"]
                res.detections.append(det)
        self.get_logger().info(
            f"detect: {len(res.detections)} ({', '.join(x.object_class for x in res.detections) or '-'}), "
            f"camera {d:.3f} m, inliers {ratio:.0%}, {1000 * (time.perf_counter() - t0):.0f} ms"
            + (f", saved {save}" if save else ""))
        gh.succeed()
        return res

    def vlm_probs(self, color, objs):
        """VLM x shape class probabilities (len(objs) x 3) from the model server, or None (then shape rules)."""
        if not self.classify_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warning("detect: /model/classify not available, shape rules decide")
            return None
        req = ClassifyCrops.Request(classes=V.CLASSES)
        for c in V.crops_for(color, objs):
            m = CompressedImageMsg()
            m.format = "jpeg"
            m.data = cv2.imencode(".jpg", c, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()
            req.crops.append(m)
        fut = self.classify_client.call_async(req)
        t_end = time.monotonic() + self.classify_timeout
        while not fut.done() and time.monotonic() < t_end:
            time.sleep(0.01)
        r = fut.result() if fut.done() else None
        if r is None or r.error:
            self.get_logger().warning(f"detect: /model/classify {'timed out' if r is None else r.error}, "
                                      f"shape rules decide")
            return None
        p = V.combine(np.asarray(r.probs, float).reshape(len(objs), len(V.CLASSES)), objs)
        self.get_logger().info(f"  vlm x shape: " + "; ".join(
            " ".join(f"{c} {v:.2f}" for c, v in zip(V.CLASSES, row)) for row in p) + f" ({r.latency_ms:.0f} ms)")
        return p

    def _save(self, color, depth, K, header):
        """color.jpg (masked), depth.png (16-bit median, mm), K.txt in save_dir/<stamp>/ for offline regression."""
        try:
            out = Path(self.save_dir).expanduser() / f"{header.stamp.sec}_{header.stamp.nanosec // 1000000:03d}"
            out.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(out / "color.jpg"), color)
            cv2.imwrite(str(out / "depth.png"), depth)
            np.savetxt(out / "K.txt", np.asarray(K, float).reshape(3, 3))
            return str(out)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warning(f"save failed: {e}")
            return None


def _args(d):
    import types
    return types.SimpleNamespace(**d)


def main():
    rclpy.init()
    node = DetectServer()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
