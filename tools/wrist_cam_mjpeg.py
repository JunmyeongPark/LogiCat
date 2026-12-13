"""Serve the wrist D435 color stream as MJPEG over HTTP (run on the robot Pi).

Raw 640x480 RGB frames (~900 KB) do not survive DDS over Wi-Fi, so the PC gets JPEG over HTTP from
http://<pi>:8080/. A crosshair marks the image center.

A topic ending in /compressed (the default) is the camera driver's own JPEG: with --no-crosshair the bytes are
served as they are, so the Pi encodes each frame once (the driver's image_transport encode also feeds
wrist_cam_throttle.py). Set the quality on the driver (pa01_vla.sh does). With the crosshair, or a raw Image topic,
this node decodes/encodes with --quality.

    source /opt/ros/lyrical/setup.bash && ROS_DOMAIN_ID=42 python3 tools/wrist_cam_mjpeg.py
"""
import argparse
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image

latest = {"jpg": None, "t": 0.0}
cond = threading.Condition()


def on_image(msg, quality, crosshair=True, max_fps=0.0):
    now = time.monotonic()
    if max_fps > 0 and now - latest["t"] < 1.0 / max_fps - 0.005:   # keep the camera's exposure, send fewer frames
        return
    latest["t"] = now
    if isinstance(msg, CompressedImage):
        if not crosshair and "jpeg" in msg.format.lower():
            publish(bytes(msg.data))   # the driver's JPEG as it is: no second encode on the Pi
            return
        img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
    else:
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding == "rgb8":
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        img = img.copy()
    h, w = img.shape[:2]
    if crosshair:
        cv2.line(img, (w // 2 - 15, h // 2), (w // 2 + 15, h // 2), (0, 255, 0), 1)
        cv2.line(img, (w // 2, h // 2 - 15), (w // 2, h // 2 + 15), (0, 255, 0), 1)
    ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if ok:
        publish(buf.tobytes())


def publish(jpg):
    with cond:
        latest["jpg"] = jpg
        cond.notify_all()


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path not in ("/", "/stream"):
            self.send_error(404)
            return
        if self.path == "/":
            body = b'<html><body style="margin:0;background:#111"><img src="/stream" style="width:100%"></body></html>'
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(body)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                with cond:
                    cond.wait(timeout=2)
                    jpg = latest["jpg"]
                if jpg is None:
                    continue
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *args):
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--topic", default="/camera/wrist_d435/color/image_raw/compressed",
                    help="CompressedImage if it ends in /compressed, else a raw Image")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--quality", type=int, default=80)
    ap.add_argument("--no-crosshair", action="store_true", help="clean frames (dataset recording)")
    ap.add_argument("--max-fps", type=float, default=0.0, help="serve at most this many frames/s (0 = every frame)")
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("wrist_cam_mjpeg")
    msg_type = CompressedImage if a.topic.rstrip("/").endswith("/compressed") else Image
    node.create_subscription(msg_type, a.topic, lambda m: on_image(m, a.quality, not a.no_crosshair, a.max_fps), qos_profile_sensor_data)
    threading.Thread(target=ThreadingHTTPServer(("0.0.0.0", a.port), Handler).serve_forever, daemon=True).start()
    print(f"serving {a.topic} on http://0.0.0.0:{a.port}/", flush=True)
    rclpy.spin(node)


if __name__ == "__main__":
    main()
