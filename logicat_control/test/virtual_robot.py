"""Virtual differential-drive robot for the tests: identified dynamics of our robot (2026-12-03 ID).

v and w each follow the command as a first-order lag with dead time: dead time 63 ms, time constant 40 ms,
steady-state gain 0.99. Integrated at 1 ms; the last command is held (like diff_drive_controller).
"""
import math

import numpy as np


class VirtualRobot:
    def __init__(self, x=0.0, y=0.0, yaw=0.0, dead=0.063, tau=0.040, gain=0.99, dt=0.001):
        self.x, self.y, self.yaw = x, y, yaw
        self.v = self.w = 0.0
        self.dead, self.tau, self.gain, self.dt = dead, tau, gain, dt
        self.t = 0.0
        self.cmds = [(-1.0, 0.0, 0.0)]     # (time the command takes effect, v, w)

    def command(self, t, v, w):
        self.cmds.append((t + self.dead, v, w))

    def advance(self, t_end):
        while self.t < t_end - 1e-12:
            u = self.cmds[0]
            while len(self.cmds) > 1 and self.cmds[1][0] <= self.t + 1e-12:
                self.cmds.pop(0)
                u = self.cmds[0]
            a = self.dt / self.tau
            self.v += (self.gain * u[1] - self.v) * a
            self.w += (self.gain * u[2] - self.w) * a
            self.x += self.v * math.cos(self.yaw) * self.dt
            self.y += self.v * math.sin(self.yaw) * self.dt
            self.yaw = math.atan2(math.sin(self.yaw + self.w * self.dt), math.cos(self.yaw + self.w * self.dt))
            self.t += self.dt


# ---- test paths: (x, y, yaw) poses every 5 cm ---------------------------------------------------------------------
def straight(length, x0=0.0, y0=0.0, yaw=0.0, step=0.05):
    s = np.linspace(0.0, length, max(2, int(round(length / step)) + 1))
    return [(x0 + c * math.cos(yaw), y0 + c * math.sin(yaw), yaw) for c in s]


def arc(radius, angle, x0=0.0, y0=0.0, yaw0=0.0, step=0.05):
    """Arc starting at (x0, y0) heading yaw0, turning left for angle > 0."""
    n = max(2, int(round(abs(radius * angle) / step)) + 1)
    sgn = 1.0 if angle >= 0 else -1.0
    cx, cy = x0 - sgn * radius * math.sin(yaw0), y0 + sgn * radius * math.cos(yaw0)
    out = []
    for t in np.linspace(0.0, angle, n):
        h = yaw0 + t
        out.append((cx + sgn * radius * math.sin(h), cy - sgn * radius * math.cos(h), h))
    return out


def join(*parts):
    out = list(parts[0])
    for p in parts[1:]:
        out += list(p[1:])
    return out


def s_path():
    a = straight(0.4)
    b = arc(0.4, math.pi / 2, *a[-1])
    c = arc(0.4, -math.pi / 2, *b[-1])
    d = straight(0.3, *c[-1])
    return join(a, b, c, d)


def arc_path():
    a = straight(0.3)
    b = arc(0.5, math.pi / 2, *a[-1])
    return join(a, b, straight(0.3, *b[-1]))
