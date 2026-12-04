"""Publish read-only calibrated OpenCR snapshots as ROS 2 joint states."""

import argparse
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
import serial

from teleop_schema import GOAL_TOPIC, JOINTS

TICKS = 4096
RAD_PER_TICK = math.tau / TICKS
RAD_S_PER_VELOCITY = 0.229 * math.tau / 60
AMPERE_PER_CURRENT = 0.00269


def parse_snapshot(line):
    prefix, *fields = line.decode("ascii").strip().split(",")
    if prefix != "state" or len(fields) != 3 * len(JOINTS):
        raise ValueError(f"Invalid or incomplete OpenCR snapshot: {line[:80]!r}")
    values = list(map(int, fields))
    samples = list(zip(values[::3], values[1::3], values[2::3]))
    for position, velocity, current in samples:
        if not (-2**31 <= position < 2**31 and -2**31 <= velocity < 2**31
                and -2**15 <= current < 2**15):
            raise ValueError("Encoder snapshot value outside register range")
    return samples


def wrap_delta(position, origin):
    return (position - origin + TICKS // 2) % TICKS - TICKS // 2


def calibrated_positions(samples, zeros, signs, gripper_ticks):
    positions = [wrap_delta(sample[0], zero) * sign * RAD_PER_TICK
                 for sample, zero, sign in zip(samples, zeros, signs)]
    if gripper_ticks is not None:
        opened, closed = gripper_ticks
        span = wrap_delta(closed, opened)
        fraction = min(max(wrap_delta(samples[4][0], opened) / span, 0.0), 1.0)
        positions[4] = 0.019 + fraction * (-0.010 - 0.019)
    return positions


def encode_goal(sequence, message):
    if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
        raise ValueError("Invalid follower goal names or positions")
    positions = dict(zip(message.name, message.position))
    if any(name not in positions or not math.isfinite(positions[name]) for name in JOINTS):
        raise ValueError("Incomplete or non-finite follower goal")
    fields = ",".join(format(positions[name], ".9g") for name in JOINTS)
    return f"g{sequence},{fields}\n".encode("ascii")


class OpenCRReadOnly(Node):
    def __init__(self, args, port):
        super().__init__(f"opencr_{args.role}_state")
        self.args = args
        self.port = port
        self.publisher = self.create_publisher(JointState, f"/{args.role}/joint_states", qos_profile_sensor_data)
        self.pending_goal = None
        self.sequence = 0
        if getattr(args, "probe_goals", False):
            self.goal_subscription = self.create_subscription(JointState, GOAL_TOPIC, self.queue_goal, 1)
            self.goal_ack = self.create_publisher(JointState, "/follower/goal_probe_ack", 1)
        self.timer = self.create_timer(1.0 / args.hz, self.poll)

    def queue_goal(self, message):
        self.pending_goal = (time.monotonic(), message)

    def probe_goal(self):
        pending, self.pending_goal = self.pending_goal, None
        if pending is None or time.monotonic() - pending[0] > 0.05:
            return
        _, message = pending
        self.sequence = (self.sequence + 1) % (2**32)
        try:
            self.port.write(encode_goal(self.sequence, message))
            expected = f"goal_ack,{self.sequence}".encode("ascii")
            if self.port.readline(128).strip() != expected:
                raise ValueError("OpenCR goal probe acknowledgement missing or out of sequence")
        except (ValueError, serial.SerialException) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=2.0)
            return
        self.goal_ack.publish(message)

    def poll(self):
        try:
            self.port.reset_input_buffer()
            self.port.write(b"s")
            samples = parse_snapshot(self.port.readline(128))
        except (ValueError, serial.SerialException) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=2.0)
            return

        positions = calibrated_positions(samples, self.args.zeros, self.args.signs, self.args.gripper_ticks)
        velocity = [v * sign * RAD_S_PER_VELOCITY for (_, v, _), sign in zip(samples, self.args.signs)]
        if self.args.gripper_ticks is not None:
            # Raw gripper angular velocity cannot populate a linear JointState velocity.
            velocity = []
        effort = [current * AMPERE_PER_CURRENT for _, _, current in samples]
        message = JointState(name=JOINTS, position=positions, velocity=velocity, effort=effort)
        message.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(message)
        self.probe_goal()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--role", required=True, choices=("leader", "follower"))
    parser.add_argument("--zeros", type=int, nargs=5, default=[2048] * 5,
                        help="Zero ticks for joint1–4 and gripper (default: 2048 each)")
    parser.add_argument("--signs", type=int, nargs=5, choices=(-1, 1), default=[1] * 5,
                        help="Encoder direction per joint (default: +1 each)")
    parser.add_argument("--gripper-ticks", type=int, nargs=2, metavar=("OPEN", "CLOSED"),
                        help="Convert gripper position to metres using these endpoints")
    parser.add_argument("--read-gripper-tick", action="store_true",
                        help="Print one raw gripper encoder reading and exit")
    parser.add_argument("--hz", type=int, default=30, choices=range(1, 51), metavar="1..50")
    parser.add_argument("--probe-goals", action="store_true", help="Test acknowledgement without motor actuation")
    args = parser.parse_args()
    if args.probe_goals and args.role != "follower":
        parser.error("only the follower can probe goals")
    if args.gripper_ticks is not None and not 0 < abs(wrap_delta(*args.gripper_ticks)) < TICKS // 2:
        parser.error("gripper requires distinct open/closed ticks within half a turn")
    if args.role == "follower" and args.gripper_ticks is None and not args.read_gripper_tick:
        parser.error("follower requires --gripper-ticks OPEN CLOSED")

    timeout = .25 if args.read_gripper_tick else .015
    with serial.Serial(args.port, 115200, timeout=timeout, write_timeout=.015, exclusive=True) as port:
        if args.read_gripper_tick:
            port.reset_input_buffer()
            port.write(b"s")
            try:
                print(parse_snapshot(port.readline(128))[-1][0] % TICKS)
            except ValueError as error:
                parser.exit(1, f"{error}\n")
            return
        rclpy.init()
        try:
            node = OpenCRReadOnly(args, port)
            try:
                rclpy.spin(node)
            finally:
                node.destroy_node()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
