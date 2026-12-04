"""Leader calibration and follower limits."""

import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "teleop_dataset"))

from builtin_interfaces.msg import Time
from teleop_relay import JOINTS, JointState, TeleopRelay, map_goal

LIMITS = (np.array([-1.0] * 4 + [-0.010]), np.array([1.0] * 4 + [0.019]))


def test_joint_names_signs_offsets_and_reversed_gripper():
    result = map_goal(JOINTS[::-1], [1.0, 0.0, 0.2, 0.1, 0.3],
                      np.array([1, -1, 1, 1]), np.array([0.2, 0.1, 0.0, 0.0]),
                      2.0, 0.0, LIMITS)
    np.testing.assert_allclose(result, [0.5, 0.0, 0.2, 0.0, 0.0045], atol=1e-7)


def test_reject_out_of_limit_arm_goal():
    with pytest.raises(ValueError, match="outside follower"):
        map_goal(JOINTS, [1.2, 0, 0, 0, 0], np.ones(4), np.zeros(4), 0, 2, LIMITS)


def test_waffle_forwards_relative_arm_and_gripper_and_records_same_values():
    relay = SimpleNamespace(
        waffle=True, reference=None, limits=LIMITS, joint_positions=TeleopRelay.joint_positions,
        follower_sample=(time.monotonic(), np.array([.3, 0, 0, 0, .01])),
        arm=Mock(), gripper=Mock(), goals=Mock(), get_clock=Mock(), get_logger=Mock(),
    )
    relay.arm.get_subscription_count.return_value = 1
    relay.gripper.get_subscription_count.return_value = 1
    relay.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    for values in ([.1, 0, 0, 0, .01], [.2, 0, 0, 0, .018]):
        TeleopRelay.forward(relay, JointState(name=JOINTS, position=values))
    np.testing.assert_allclose(relay.goals.publish.call_args_list[0].args[0].position, [.3, 0, 0, 0, .01])
    arm = relay.arm.publish.call_args.args[0]
    gripper = relay.gripper.publish.call_args.args[0]
    recorded = relay.goals.publish.call_args.args[0]
    assert arm.joint_names == JOINTS[:4]
    assert gripper.joint_names == JOINTS[4:]
    assert arm.points[0].time_from_start.nanosec == 100_000_000
    sent = list(arm.points[0].positions) + list(gripper.points[0].positions)
    np.testing.assert_allclose(sent, [.4, 0, 0, 0, .018])
    assert list(recorded.position) == sent
    TeleopRelay.forward(relay, JointState(name=JOINTS, position=[.2, 0, 0, 0, .5]))
    assert relay.arm.publish.call_count == 2
