"""detect_server frame capture (2026-12-09 plan S6): the image callback only stores the message pair, decoding and the
jaw mask run in the goal (capture), and frame_timeout 0 waits until the frames come or the goal is canceled."""
import threading
import time

import numpy as np
import pytest
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

from logicat_perception.detect_server import DetectServer


def color_msg(v=10):
    m = Image()
    m.height, m.width, m.encoding, m.step = 4, 6, "bgr8", 18
    m.data = bytes([v]) * (4 * 18)
    return m


def depth_msg(mm=500):
    m = Image()
    m.height, m.width, m.encoding, m.step = 4, 6, "16UC1", 12
    m.data = np.full((4, 6), mm, np.uint16).tobytes()
    return m


class FakeGoal:
    def __init__(self):
        self.is_cancel_requested = False


@pytest.fixture(scope="module")
def server():
    rclpy.init()
    orig = Node.__init__

    def init_with_overrides(self, name, *a, **kw):   # raw images, no jaw mask file
        kw.setdefault("parameter_overrides", [Parameter("compressed", value=False),
                                              Parameter("jaw_mask", value="none")])
        orig(self, name, *a, **kw)
    Node.__init__ = init_with_overrides
    try:
        s = DetectServer()
    finally:
        Node.__init__ = orig
    yield s
    s.destroy_node()
    rclpy.shutdown()


def feed_after(server, pairs, delay=0.05):
    def run():
        time.sleep(delay)
        for c, d in pairs:
            server.on_pair(c, d)
    t = threading.Thread(target=run)
    t.start()
    return t


def test_callback_only_stores_messages(server):
    with server.lock:
        server.buf, server.want = [], 1
    c, d = color_msg(), depth_msg()
    server.on_pair(c, d)
    with server.lock:
        assert server.buf == [(c, d)]          # the messages themselves, not decoded images
        server.buf, server.want = [], 0


def test_capture_decodes_in_the_goal(server):
    t = feed_after(server, [(color_msg(20), depth_msg(700)), (color_msg(30), depth_msg(800))])
    frames, got = server.capture(2, FakeGoal())
    t.join()
    assert got == 2 and frames is not None and len(frames) == 2
    color, depth, _ = frames[1]
    assert color.shape == (4, 6, 3) and int(color[0, 0, 0]) == 30
    assert depth.shape == (4, 6) and int(depth[0, 0]) == 800


def test_no_timeout_waits_until_canceled(server):
    assert server.frame_timeout == 0.0
    g = FakeGoal()
    threading.Timer(0.3, lambda: setattr(g, "is_cancel_requested", True)).start()
    t0 = time.monotonic()
    frames, got = server.capture(1, g)
    assert frames is None and got == 0
    assert time.monotonic() - t0 >= 0.25        # it waited instead of giving up


def test_pairs_before_the_request_are_not_used(server):
    server.on_pair(color_msg(1), depth_msg(1))  # nobody asked: dropped
    t = feed_after(server, [(color_msg(40), depth_msg(900))])
    frames, _ = server.capture(1, FakeGoal())
    t.join()
    assert int(frames[0][0][0, 0, 0]) == 40
