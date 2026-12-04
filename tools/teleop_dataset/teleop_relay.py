"""Map calibrated leader JointState positions to follower goals in rad and m."""

import argparse
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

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


def relative_goal(leader, leader_start, follower_start, limits):
    lower, upper = limits
    return np.clip(follower_start + (leader - leader_start), lower, upper).tolist()


def position_trajectory(names, positions):
    message = JointTrajectory(joint_names=names)
    point = JointTrajectoryPoint(positions=positions)
    point.time_from_start.nanosec = 100_000_000
    message.points = [point]
    return message


class TeleopRelay(Node):
    def __init__(self, args):
        super().__init__("teleop_relay")
        self.limits = urdf_limits(args.urdf)
        self.waffle = args.waffle
        self.goals = self.create_publisher(JointState, GOAL_TOPIC, 1)
        if self.waffle:
            self.reference = None
            self.follower_sample = None
            self.follower = self.create_subscription(
                JointState, args.follower_state, self.read_follower, qos_profile_sensor_data,
            )
            self.arm = self.create_publisher(JointTrajectory, args.arm_command, 1)
            self.gripper = self.create_publisher(JointTrajectory, args.gripper_command, 1)
        else:
            self.mapping = (
                np.array(args.signs), np.array(args.offsets), args.gripper_open,
                args.gripper_closed, self.limits,
            )
        self.leader = self.create_subscription(
            JointState, LEADER_TOPIC, self.forward, qos_profile_sensor_data,
        )

    @staticmethod
    def joint_positions(message):
        if len(message.name) != len(message.position) or len(set(message.name)) != len(message.name):
            raise ValueError("Invalid JointState")
        positions = state_from_joint_states(message.name, message.position).astype(float)
        if not np.isfinite(positions).all():
            raise ValueError("Non-finite joint position")
        return positions

    def read_follower(self, message):
        try:
            self.follower_sample = (time.monotonic(), self.joint_positions(message))
        except (KeyError, ValueError):
            self.follower_sample = None

    def forward(self, message):
        try:
            if self.waffle:
                if (self.follower_sample is None or time.monotonic() - self.follower_sample[0] > .5
                        or not self.arm.get_subscription_count()
                        or not self.gripper.get_subscription_count()):
                    return
                leader = self.joint_positions(message)
                lower, upper = self.limits
                if not lower[4] - 1e-5 <= leader[4] <= upper[4] + 1e-5:
                    raise ValueError("Waffle leader gripper must use metres within the model limits")
                if self.reference is None:
                    follower = self.follower_sample[1]
                    if (follower < lower - 1e-5).any() or (follower > upper + 1e-5).any():
                        raise ValueError("Follower reference outside joint limits")
                    self.reference = (leader, follower)
                    self.get_logger().info("Captured leader and follower starting positions")
                positions = relative_goal(leader, *self.reference, self.limits)
                self.arm.publish(position_trajectory(JOINTS[:4], positions[:4]))
                self.gripper.publish(position_trajectory(JOINTS[4:], positions[4:]))
            else:
                positions = map_goal(message.name, message.position, *self.mapping)
        except (KeyError, ValueError) as error:
            self.get_logger().warning(f"Teleop sample rejected: {error}", throttle_duration_sec=2.0)
            return
        goal = JointState(name=JOINTS, position=positions)
        goal.header.stamp = self.get_clock().now().to_msg()
        self.goals.publish(goal)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, required=True, help="Follower URDF with position limits")
    parser.add_argument("--waffle", action="store_true", help="Capture initial positions and drive Waffle position controllers")
    parser.add_argument("--follower-state", default="/joint_states")
    parser.add_argument("--arm-command", default="/arm_controller/joint_trajectory")
    parser.add_argument("--gripper-command", default="/gripper_controller/joint_trajectory")
    parser.add_argument("--signs", type=int, choices=(-1, 1), nargs=4)
    parser.add_argument("--offsets", type=float, nargs=4, help="Follower offsets in rad")
    parser.add_argument("--gripper-open", type=float, help="Leader open position in unwrapped rad")
    parser.add_argument("--gripper-closed", type=float, help="Leader closed position in unwrapped rad")
    args = parser.parse_args(remove_ros_args()[1:])
    legacy = (args.signs, args.offsets, args.gripper_open, args.gripper_closed)
    if args.waffle:
        if any(value is not None for value in legacy):
            parser.error("--waffle uses the arms' initial positions without manual offsets")
    else:
        if any(value is None for value in legacy):
            parser.error("provide --waffle or all four legacy calibration options")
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
