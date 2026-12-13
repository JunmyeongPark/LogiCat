"""Relay the wrist D435 detection topics at a lower rate (run on the robot Pi).

The camera keeps its own frame rate (same exposure as the dataset); only what crosses Wi-Fi is thinned.
Republishes camera_info, color/image_raw/compressed and aligned_depth_to_color/image_raw/compressedDepth
under --out (default /camera/wrist_d435_lo) at about --hz, as matched color/depth pairs (stamps within --slop).
Color does not wait for depth: when no color went out for --color-gap / --hz s of wall time (aligned depth late or
slow), the newest color goes out alone, so color-only readers (the VLA pick) keep getting frames. Depth still goes out
only with the color of its pair, which can then be older than a color-only frame already sent (pick_server drops
frames older than the newest it has). --color-gap 0 = color only in pairs (before 2026-12-12).
On the PC: WRIST_NS=/camera/wrist_d435_lo python ... floor_classify.py

    source /opt/ros/lyrical/setup.bash && ROS_DOMAIN_ID=42 python3 tools/wrist_cam_throttle.py --hz 10
"""
import argparse
import time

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
    ap.add_argument("--color-gap", type=float, default=2.0,
                    help="send the newest color alone after this many 1/--hz periods without a color; 0 = never "
                         "(2026-12-12: depth alignment at 4 Hz held the paired color to 2.5 Hz -> VLA F90 no_image)")
    ap.add_argument("--reliable", action="store_true",
                    help="reliable publishers (match best_effort and reliable subscribers, e.g. detect_server)")
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("wrist_cam_throttle")
    out_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE) if a.reliable else qos_profile_sensor_data
    pub = {k: node.create_publisher(t, a.out + k, out_qos)
           for k, t in ((COLOR, CompressedImage), (DEPTH, CompressedImage), (INFO, CameraInfo))}
    period = 1.0 / a.hz - 0.01
    # depth_t: stamp of the last depth sent; color_w: wall time of the last color sent; sent: its recent stamps
    st = {"depth_t": -1.0, "color_w": -1e9, "sent": [], "colors": [], "depths": [], "info": None}

    def send_color(c):
        st["color_w"] = time.monotonic()
        st["sent"] = (st["sent"] + [stamp(c)])[-10:]
        pub[COLOR].publish(c)
        if st["info"] is not None:
            pub[INFO].publish(st["info"])

    def try_send():
        """Newest depth at least a period after the last one goes out with its color (sent now if not sent yet)."""
        for d in reversed(st["depths"]):
            t = stamp(d)
            if t - st["depth_t"] < period:
                continue
            c = min(st["colors"], key=lambda c: abs(stamp(c) - t), default=None)
            if c is None or abs(stamp(c) - t) > a.slop:
                continue
            if stamp(c) not in st["sent"]:
                send_color(c)
            st["depth_t"] = t
            pub[DEPTH].publish(d)
            return

    def on_color(m):
        st["colors"] = (st["colors"] + [m])[-10:]   # 0.33 s at 30 fps: aligned depth comes late
        try_send()
        if a.color_gap > 0 and time.monotonic() - st["color_w"] >= a.color_gap / a.hz:
            send_color(m)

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
