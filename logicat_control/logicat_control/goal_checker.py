"""End of a path: position, then heading (no ROS).

Tolerances are the team nav2.yaml goal checkers (plan D5):
  NORMAL              general_goal_checker  0.25 m, then heading within 0.25 rad of the last pose (ALIGN if not)
  APPROACH, precise   precise_goal_checker  0.02 m, then heading within 0.05 rad
  REVERSE             0.02 m (pp_follower Reverse), heading only with precise_end
Position is reached when the robot is within the tolerance of the path end (only checked with less than
path_length_tolerance of path left, like Nav2, so an out-and-back path does not end at its start), or when the
closest path point is the last one (as pp_controller does: the robot passed the end).
Stateful like Nav2's checkers: once the position is reached only the heading is turned to (ALIGN).
"""
import math
from dataclasses import dataclass

from logicat_control.lateral_controller import STEP, wrap


@dataclass
class GoalParams:
    xy_tolerance: float = 0.25             # NORMAL [m]
    yaw_tolerance: float = 0.25            # NORMAL [rad]
    precise_xy_tolerance: float = 0.02     # APPROACH / precise_end [m]
    precise_yaw_tolerance: float = 0.05    # APPROACH / precise_end [rad]
    reverse_xy_tolerance: float = 0.02     # REVERSE without precise_end [m]
    path_length_tolerance: float = 1.0     # check the distance to the end only with less path than this left [m]
    align_w: float = 0.4                   # max turn rate when turning to the end heading [rad/s]
    align_w_min: float = 0.12              # min turn rate [rad/s]
    align_gain: float = 1.5                # turn rate per rad of heading error


class GoalChecker:
    def __init__(self, params=None):
        self.p = params or GoalParams()

    def tolerances(self, mode, precise):
        """mode 'normal' / 'approach' / 'reverse' -> (xy tolerance, yaw tolerance or None = heading not checked)."""
        p = self.p
        if mode == 'approach' or precise:
            return p.precise_xy_tolerance, p.precise_yaw_tolerance
        if mode == 'reverse':
            return p.reverse_xy_tolerance, None
        return p.xy_tolerance, p.yaw_tolerance

    def position_reached(self, dist_end, idx, n, xy_tol):
        """dist_end: robot to the path end [m]; idx: closest point; n: index of the last point."""
        remaining = (n - idx) * STEP
        near = dist_end < xy_tol and remaining <= max(self.p.path_length_tolerance, xy_tol)
        return near or (idx >= n - 1 and remaining < xy_tol + STEP)

    @staticmethod
    def heading_error(yaw, goal_yaw):
        return wrap(goal_yaw - yaw)

    def heading_reached(self, yaw, goal_yaw, yaw_tol):
        return yaw_tol is None or abs(self.heading_error(yaw, goal_yaw)) <= yaw_tol

    def align_command(self, yaw, goal_yaw):
        """Turn rate towards the end heading (as pp_follower: fast far away, at least align_w_min)."""
        p = self.p
        err = self.heading_error(yaw, goal_yaw)
        return math.copysign(min(p.align_w, max(p.align_w_min, p.align_gain * abs(err))), err)
