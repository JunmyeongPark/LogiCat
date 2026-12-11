"""Relay the wrist D435 detection topics at a lower rate (run on the robot Pi).

The camera keeps its own frame rate (same exposure as the dataset); only what crosses Wi-Fi is thinned.
Republishes camera_info, color/image_raw/compressed and aligned_depth_to_color/image_raw/compressedDepth
under --out (default /camera/wrist_d435_lo) at about --hz, as matched color/depth pairs.
On the PC: WRIST_NS=/camera/wrist_d435_lo python ... floor_classify.py

    source /opt/ros/lyrical/setup.bash && ROS_DOMAIN_ID=42 python3 tools/wrist_cam_throttle.py --hz 10
"""
import argparse

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage

COLOR = "/color/image_raw/compressed"
DEPTH = "/aligned_depth_to_color/image_raw/compressedDepth"
INFO = "/color/camera_info"


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ns", default="/camera/wrist_d435")
    ap.add_argument("--out", default="/camera/wrist_d435_lo")
    ap.add_argument("--hz", type=float, default=10.0)
    ap.add_argument("--slop", type=float, default=0.02, help="max color/depth stamp gap of a pair (s)")
    ap.add_argument("--reliable", action="store_true",
                    help="reliable publishers (match best_effort and reliable subscribers, e.g. detect_server)")
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("wrist_cam_throttle")
    out_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE) if a.reliable else qos_profile_sensor_data
    pub = {k: node.create_publisher(t, a.out + k, out_qos)
           for k, t in ((COLOR, CompressedImage), (DEPTH, CompressedImage), (INFO, CameraInfo))}
    st = {"sent_t": -1.0, "colors": [], "depths": [], "info": None}

    def try_send():
        for d in reversed(st["depths"]):
            t = stamp(d)
            if t - st["sent_t"] < 1.0 / a.hz - 0.01:
                continue
            c = min(st["colors"], key=lambda c: abs(stamp(c) - t), default=None)
            if c is not None and abs(stamp(c) - t) <= a.slop:
                st["sent_t"] = t
                pub[COLOR].publish(c)
                pub[DEPTH].publish(d)
                if st["info"] is not None:
                    pub[INFO].publish(st["info"])
                return

    def on_color(m):
        st["colors"] = (st["colors"] + [m])[-6:]
        try_send()

    def on_depth(m):
        st["depths"] = (st["depths"] + [m])[-3:]
        try_send()

    def on_info(m):
        st["info"] = m

    node.create_subscription(CompressedImage, a.ns + COLOR, on_color, qos_profile_sensor_data)
    node.create_subscription(CompressedImage, a.ns + DEPTH, on_depth, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, a.ns + INFO, on_info, qos_profile_sensor_data)
    print(f"relaying {a.ns} -> {a.out} at {a.hz} Hz", flush=True)
    rclpy.spin(node)


if __name__ == "__main__":
    main()
