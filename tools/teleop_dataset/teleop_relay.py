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
    parser = argparse.ArgumentParser(
        description="리더 관절 상태를 팔로워 목표로 변환합니다.",
        usage=(
            "%(prog)s --waffle --urdf FOLLOWER_URDF "
            "[--follower-state TOPIC] [--arm-command TOPIC] [--gripper-command TOPIC]\n"
            "       %(prog)s --urdf FOLLOWER_URDF --signs S1 S2 S3 S4 "
            "--offsets Q1 Q2 Q3 Q4 --gripper-open RAD --gripper-closed RAD"
        ),
        epilog=("Waffle 모드는 두 팔의 초기 관절값을 자동으로 읽습니다. "
                "팔로워를 observe에 정착시킨 뒤 실행하세요. "
                "입력 팔 관절 단위는 rad, 그리퍼 단위는 m입니다."),
    )
    parser.add_argument("--urdf", type=Path, required=True, metavar="FOLLOWER_URDF",
                        help="팔로워 관절 한계가 들어 있는 URDF 파일")
    waffle = parser.add_argument_group("Waffle 위치 제어")
    waffle.add_argument("--waffle", action="store_true",
                        help="두 팔의 초기값을 기준으로 리더 변화량을 위치 컨트롤러에 전송")
    waffle.add_argument("--follower-state", default="/joint_states", metavar="TOPIC",
                        help="팔로워 상태 토픽 (기본 /joint_states)")
    waffle.add_argument("--arm-command", default="/arm_controller/joint_trajectory", metavar="TOPIC",
                        help="팔 명령 토픽 (기본 /arm_controller/joint_trajectory)")
    waffle.add_argument("--gripper-command", default="/gripper_controller/joint_trajectory", metavar="TOPIC",
                        help="그리퍼 명령 토픽 (기본 /gripper_controller/joint_trajectory)")
    legacy_args = parser.add_argument_group("기존 목표 발행 모드 (--waffle 없이 사용)")
    legacy_args.add_argument("--signs", type=int, choices=(-1, 1), nargs=4, metavar="SIGN",
                             help="팔 4축의 방향")
    legacy_args.add_argument("--offsets", type=float, nargs=4, metavar="RAD",
                             help="팔 4축의 위치 오프셋")
    legacy_args.add_argument("--gripper-open", type=float, metavar="RAD",
                             help="리더 그리퍼가 열린 모터 각도")
    legacy_args.add_argument("--gripper-closed", type=float, metavar="RAD",
                             help="리더 그리퍼가 닫힌 모터 각도")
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
