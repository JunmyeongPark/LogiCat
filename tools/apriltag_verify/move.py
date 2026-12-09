"""Small safe base moves for the tag test: --fwd metres (forward only) or --turn degrees (left +), odom closed loop.
Stops if the front lidar sector (+-30 deg) sees anything closer than 0.20 m; refuses turns if anything is
within 0.30 m all around (returns < 0.18 m are the robot itself) (arm/bin clearance).

    python3 move.py --fwd 0.10
    python3 move.py --turn -15
"""
import argparse
import math
import sys

import rclpy

from drive_capture import Driver, wrap

# This robot's driver has both wheel directions reversed (LogiCat team config): +x / +yaw commands move it
# backward / clockwise, and odom integrates the commands. Flip both so --fwd/--turn are physical.
REVERSED = 1.0  


def rear_min(s):
    """Closest return within +-40 deg of straight back, ignoring the robot itself (< 0.18 m)."""
    best = float("inf")
    for i, r in enumerate(s.ranges):
        a = wrap(s.angle_min + i * s.angle_increment)
        if abs(abs(a) - math.pi) < math.radians(40) and math.isfinite(r) and r > 0.18:
            best = min(best, r)
    return best


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--fwd", type=float)
    g.add_argument("--turn", type=float)
    g.add_argument("--back", type=float, help="metres backward; refused unless the rear lidar sector is clear")
    a = ap.parse_args()
    if a.fwd is not None and not 0 < a.fwd <= 0.5:
        sys.exit("--fwd must be in (0, 0.5] m")
    rclpy.init()
    n = Driver(0.20)
    try:
        while n.pose is None or n.front_min == float("inf"):
            rclpy.spin_once(n, timeout_sec=0.1)
        n.spin_for(0.3)
        p0 = n.pose
        if a.back is not None:
            if not 0 < a.back <= 0.3:
                sys.exit("--back must be in (0, 0.3] m")
            rear = rear_min(n.scan)
            if rear < a.back + 0.30:
                sys.exit(f"refuse back: rear lidar {rear:.2f} m")
            n.forward(a.back, p0[:2], sign=-REVERSED)
        elif a.fwd is not None:
            n.forward(a.fwd, p0[:2], sign=REVERSED)
        else:
            if n.all_min < 0.30:
                sys.exit(f"refuse turn: something {n.all_min:.2f} m from the lidar")
            n.turn_to(wrap(p0[2] + REVERSED * math.radians(a.turn)))
        n.spin_for(0.5)
        p = n.pose
        print(f"moved: d {math.hypot(p[0] - p0[0], p[1] - p0[1]):.3f} m, yaw {REVERSED * math.degrees(wrap(p[2] - p0[2])):+.1f} deg (physical); "
              f"odom ({p[0]:.3f}, {p[1]:.3f}, {math.degrees(p[2]):.1f}); front lidar min {n.front_min:.2f} m")
    finally:
        n.stop()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
