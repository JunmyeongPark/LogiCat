#!/usr/bin/env python3
"""Move only the gripper to one command value (m, -0.010 closed .. 0.019 open) and print where it ended up.

For measuring the real jaw opening with calipers against the command value. Moves the gripper, nothing else.

    python3 tools/gripper_to.py 0.019
"""
import argparse
import time

import rclpy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

LOWER, UPPER, SPAN = -0.010, 0.019, 3223 - 1586  # driver limits and this robot's open..closed ticks


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("value", type=float, help="gripper command in m, -0.010 (closed) .. 0.019 (open)")
    ap.add_argument("--seconds", type=float, default=1.5)
    a = ap.parse_args()
    if not LOWER <= a.value <= UPPER:
        ap.error(f"value must be within [{LOWER}, {UPPER}]")
    rclpy.init()
    node = rclpy.create_node("logicat_gripper_to")
    pub = node.create_publisher(JointTrajectory, "/gripper_controller/joint_trajectory", 1)
    last = {}
    node.create_subscription(JointState, "/joint_states", lambda m: last.update(dict(zip(m.name, m.position))), 10)
    t_end = time.monotonic() + 3.0
    while pub.get_subscription_count() == 0 and time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        raise SystemExit("gripper_controller is not listening: is bringup running?")
    pt = JointTrajectoryPoint(positions=[a.value])
    pt.time_from_start.sec, pt.time_from_start.nanosec = divmod(int(a.seconds * 1e9), 10**9)
    pub.publish(JointTrajectory(joint_names=["gripper_left_joint"], points=[pt]))
    t_end = time.monotonic() + a.seconds + 1.5
    while time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    g = last.get("gripper_left_joint")
    if g is None:
        print(f"command {a.value:+.4f} m sent; no /joint_states received")
    else:
        print(f"command {a.value:+.4f} m -> joint_states {g:+.4f} m "
              f"(closing tick {(UPPER - g) / (UPPER - LOWER) * SPAN:.0f} of {SPAN})")
    rclpy.shutdown()


if __name__ == "__main__":
    main()
