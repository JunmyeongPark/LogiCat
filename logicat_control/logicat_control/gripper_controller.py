"""Gripper: open / close trajectory requests and the holding check (no ROS).

Holding = /joint_states gripper_left_joint position > grip_closed + empty_margin (as ik_executor and the mission).
Real-robot values (logicat_mission real.launch.py): open 0.0215 (above the mission's open_threshold 0.020),
closed -0.010 (ros2_control lower limit since 12-11), empty margin 0.002.
"""
from dataclasses import dataclass

from logicat_control import arm_ik


@dataclass
class GripperParams:
    joint: str = arm_ik.GRIPPER_JOINT
    grip_open: float = 0.0215      # m, within -0.010 .. 0.0225
    grip_closed: float = -0.010    # command when closing (driver minimum, ros2_control lower limit since 12-11)
    empty_margin: float = 0.002    # <= grip_closed + margin: nothing held
    gripper_time: float = 1.0      # s for one open / close
    settle: float = 0.3            # s to wait after it


class GripperController:
    def __init__(self, params=None):
        self.p = params or GripperParams()

    def command(self, open_):
        """(joint names, points, times) for opening (True) or closing (False)."""
        p = self.p
        pos = p.grip_open if open_ else p.grip_closed
        pos = min(max(pos, arm_ik.GRIP_MIN), arm_ik.GRIP_MAX)
        return [p.joint], [[pos]], [p.gripper_time]

    def position(self, robot):
        """Gripper joint position [m], or None without /joint_states."""
        return robot.joint(self.p.joint)

    def holding(self, robot):
        """True / False, or None without /joint_states."""
        pos = self.position(robot)
        if pos is None:
            return None
        return pos > self.p.grip_closed + self.p.empty_margin
