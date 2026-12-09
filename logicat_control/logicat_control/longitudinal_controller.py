"""Longitudinal part: speed per mode, slow-down before the end, wheel limit, acceleration limit (no ROS).

Speed profile as in pp_controller.py (feed-forward, enough for the identified dynamics: dead time 63 ms, time constant
40 ms, gain 0.99): constant mode speed; within `approach` of the path end it drops linearly to v_min.
Wheel limit: if the faster wheel v +- w*track/2 would exceed wheel_max, v and w are scaled down together so the arc
(curvature) is kept. Acceleration limit: new (velocity_smoother was removed); 0 = off.
"""
from dataclasses import dataclass


@dataclass
class LongitudinalParams:
    v_normal: float = 0.20         # m/s NORMAL (real robot starts at 0.08, plan S8/S10)
    v_approach: float = 0.04       # m/s APPROACH (team Approach vx_max)
    v_reverse: float = 0.05        # m/s REVERSE (team retreat_speed)
    v_straight: float = 0.10       # m/s STRAIGHT forward (team clear_speed)
    v_straight_back: float = 0.05  # m/s STRAIGHT backward (team retreat_speed)
    w_spin: float = 0.6            # rad/s SPIN (slows down near the end, see spin_* in core)
    approach: float = 0.40         # m before the end where the speed starts to drop
    v_min: float = 0.05            # m/s floor of that slow-down (never above the mode speed)
    wheel_max: float = 0.23        # m/s per wheel, 0 = off
    track: float = 0.288           # m between the wheels
    max_accel: float = 3.0         # m/s^2, 0 = off (team velocity_smoother max_accel)
    max_ang_accel: float = 3.5     # rad/s^2, 0 = off


class LongitudinalController:
    def __init__(self, params=None):
        self.p = params or LongitudinalParams()
        self.last = (0.0, 0.0)     # last command out of limit_accel()

    def mode_speed(self, mode):
        """mode: 'normal', 'approach', 'reverse' -> target speed [m/s] (magnitude)."""
        p = self.p
        return {'normal': p.v_normal, 'approach': p.v_approach, 'reverse': p.v_reverse}[mode]

    def speed(self, mode, remaining):
        """Speed magnitude for a path mode with `remaining` m of path left."""
        p = self.p
        v = self.mode_speed(mode)
        v_min = min(p.v_min, v)
        return v if remaining > p.approach else max(v_min, v * remaining / p.approach)

    def straight_speed(self, remaining, backward):
        """STRAIGHT: speed magnitude with the same slow-down before the end."""
        p = self.p
        v = p.v_straight_back if backward else p.v_straight
        v_min = min(p.v_min, v)
        return v if remaining > p.approach else max(v_min, v * remaining / p.approach)

    def wheel_limit(self, v, w):
        p = self.p
        if p.wheel_max > 0:
            need = abs(v) + abs(w) * (p.track / 2)      # fastest wheel
            if need > p.wheel_max:
                f = p.wheel_max / need
                v, w = v * f, w * f
        return v, w

    def limit_accel(self, v, w, dt):
        """Limit the change from the last command (each axis on its own); remembers the result."""
        p = self.p
        lv, lw = self.last
        if p.max_accel > 0 and dt > 0:
            dv = p.max_accel * dt
            v = min(max(v, lv - dv), lv + dv)
        if p.max_ang_accel > 0 and dt > 0:
            dw = p.max_ang_accel * dt
            w = min(max(w, lw - dw), lw + dw)
        self.last = (v, w)
        return v, w

    def reset(self, v=0.0, w=0.0):
        """After a stop (zero command sent) the next ramp starts from (v, w)."""
        self.last = (v, w)
