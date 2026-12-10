"""Is the motion still going well? (no ROS)

  lateral error above max_lateral_error           -> FAILED 106 (on, 0.20 m as pp_follower --max-error)
  no `progress_distance` of progress in `progress_time` while commanding -> FAILED 105 (off: progress_time 0)
  over the time budget  base + factor * length / speed                    -> FAILED 107 (off: time_budget_base 0)
Timeouts are off by default (plan decision 9). Time with a stale pose does not count (pause()).
"""
from dataclasses import dataclass

ERROR_NO_PROGRESS = 105
ERROR_OFF_PATH = 106
ERROR_TIMEOUT = 107


@dataclass
class ProgressParams:
    max_lateral_error: float = 0.20    # m, 0 = off
    progress_time: float = 0.0         # s without progress -> 105, 0 = off
    progress_distance: float = 0.02    # m (or rad for SPIN / ALIGN) that counts as progress
    time_budget_base: float = 0.0      # s, 0 = off
    time_budget_factor: float = 3.0    # budget = base + factor * length / speed


class ProgressChecker:
    def __init__(self, params=None):
        self.p = params or ProgressParams()
        self.reset(0.0, 0.0, 1.0)

    def reset(self, now, length, speed):
        """New motion: `length` [m or rad] at `speed` [m/s or rad/s]."""
        p = self.p
        self.deadline = None
        if p.time_budget_base > 0:
            self.deadline = now + p.time_budget_base + p.time_budget_factor * length / max(abs(speed), 0.01)
        self.mark = None           # (time, progress) for the no-progress check

    def pause(self, dt):
        """Stale pose: wait without counting the time."""
        if self.deadline is not None:
            self.deadline += dt
        self.mark = None

    def check(self, now, lateral_error, progress, commanding):
        """progress: a value that grows while the motion advances (path s, distance or angle done).
        Returns (error_code, detail) or None."""
        p = self.p
        if p.max_lateral_error > 0 and abs(lateral_error) > p.max_lateral_error:
            return ERROR_OFF_PATH, f'lateral error {abs(lateral_error):.2f} m > {p.max_lateral_error:.2f} m'
        if p.progress_time > 0:
            if not commanding or self.mark is None or progress > self.mark[1] + p.progress_distance:
                self.mark = (now, progress)
            elif now - self.mark[0] > p.progress_time:
                return ERROR_NO_PROGRESS, f'no progress for {now - self.mark[0]:.1f} s'
        if self.deadline is not None and now > self.deadline:
            return ERROR_TIMEOUT, 'over the time budget'
        return None
