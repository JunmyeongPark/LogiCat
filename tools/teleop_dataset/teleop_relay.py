"""Map calibrated leader JointState positions to follower goals in rad and m."""

import argparse
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState

from teleop_schema import GOAL_TOPIC, JOINTS, LEADER_TOPIC, state_from_joint_states, urdf_limits


def map_goal(names, positions, signs, offsets, gripper_open, gripper_closed, limits):
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError("Invalid leader JointState")
    state = state_from_joint_states(names, positions).astype(float)
    if not np.isfinite(state).all():
        raise ValueError("Non-finite leader position")

    goal = state.copy()
    goal[:4] = signs * state[:4] + offsets
    lower, upper = limits
    fraction = (state[4] - gripper_open) / (gripper_closed - gripper_open)
    goal[4] = upper[4] + np.clip(fraction, 0, 1) * (lower[4] - upper[4])
    if (goal < lower - 1e-7).any() or (goal > upper + 1e-7).any():
        raise ValueError("Mapped goal outside follower joint limits")
    return np.clip(goal, lower, upper).tolist()


class TeleopRelay(Node):
    def __init__(self, args):
        super().__init__("teleop_relay")
        self.mapping = (
            np.array(args.signs), np.array(args.offsets), args.gripper_open,
            args.gripper_closed, urdf_limits(args.urdf),
        )
        self.goals = self.create_publisher(JointState, GOAL_TOPIC, 1)
        self.leader = self.create_subscription(
            JointState, LEADER_TOPIC, self.forward, qos_profile_sensor_data,
        )

    def forward(self, message):
        try:
            positions = map_goal(message.name, message.position, *self.mapping)
        except (KeyError, ValueError) as error:
            self.get_logger().warning(f"Leader sample rejected: {error}", throttle_duration_sec=2.0)
            return
        goal = JointState(name=JOINTS, position=positions)
        goal.header.stamp = self.get_clock().now().to_msg()
        self.goals.publish(goal)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, required=True, help="Follower URDF with position limits")
    parser.add_argument("--signs", type=int, choices=(-1, 1), nargs=4, required=True)
    parser.add_argument("--offsets", type=float, nargs=4, required=True, help="Follower offsets in rad")
    parser.add_argument("--gripper-open", type=float, required=True, help="Leader open position in unwrapped rad")
    parser.add_argument("--gripper-closed", type=float, required=True, help="Leader closed position in unwrapped rad")
    args = parser.parse_args(remove_ros_args()[1:])
    if not np.isfinite([*args.offsets, args.gripper_open, args.gripper_closed]).all():
        parser.error("calibration values must be finite")
    if abs(args.gripper_open - args.gripper_closed) < 1e-6:
        parser.error("gripper endpoints must be distinct")

    rclpy.init()
    try:
        relay = TeleopRelay(args)
        try:
            rclpy.spin(relay)
        finally:
            relay.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
