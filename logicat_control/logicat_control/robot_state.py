"""Robot state the control_master fills every tick (plain data, no ROS)."""
import math
from dataclasses import dataclass, field


@dataclass
class Pose2D:
    x: float
    y: float
    yaw: float
    stamp: float          # [s] time of the TF the pose came from (same clock as the tick's `now`)


@dataclass
class RobotState:
    pose: Pose2D = None                          # map -> base_footprint, None while there is no TF
    joints: dict = field(default_factory=dict)   # /joint_states name -> position

    def joint(self, name):
        """Position of joint `name`, or None if it was never received."""
        v = self.joints.get(name)
        return None if v is None or math.isnan(v) else v
