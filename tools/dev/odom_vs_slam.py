#!/usr/bin/env python3
"""Compare wheel odometry with Cartographer's pose on recorded real-robot bags (PC), to see what needs calibrating.

SLAM pose = map -> odom (from /tf, interpolated) * odom -> base_footprint (/odom). Cartographer fuses odometry but
its pose is mostly scan matched, so in the maze it is the better of the two. Not ground truth.
Segments are found on the odom track (0.25 s smoothing):
  spin      |w| > 0.15 rad/s and |v| < 0.01 m/s for at least 4 s (the 360 deg spin before a run, in-place turns)
            -> odom yaw change / SLAM yaw change. Above 1: odom over-reports turning (effective wheel separation
               larger than wheel_separation 0.288, or the wheels scrub). Also the SLAM base position fitted as
               p = c + R(yaw) d: d (robot frame) is where the robot really turns about, seen from base_footprint.
               A d that repeats across spins means the base_scan offset in the URDF is off by -d, or the turning
               centre is not the wheel axle (slip, caster drag).
  straight  |w| < 0.03 rad/s and v > 0.03 m/s for at least 2 s
            -> odom distance / SLAM distance. Above 1: odom over-reports distance (effective radius < 0.033).
               Also the direction of travel in the SLAM base frame: a steady sideways angle means the base_scan
               yaw in the URDF is off by that angle (the robot drives straight along its wheels).
Usage:  python3 odom_vs_slam.py BAG [BAG ...] [--since EPOCH] [--until EPOCH]
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from path_on_map import compose, read  # noqa: E402


def runs(mask, t, min_s):
    """[start, end) index pairs of True runs lasting at least min_s seconds."""
    out, i, n = [], 0, len(mask)
    while i < n:
        if mask[i]:
            j = i
            while j < n and mask[j]:
                j += 1
            if t[j - 1] - t[i] >= min_s:
                out.append((i, j))
            i = j
        else:
            i += 1
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--since', type=float, default=-np.inf)
    ap.add_argument('--until', type=float, default=np.inf)
    a = ap.parse_args()
    spins, straights = [], []
    for bag in a.bags:
        odom, m2o = read(bag)
        if m2o is None or len(m2o) < 10:
            print(f'{os.path.basename(bag)}: no map -> odom in /tf, skipped')
            continue
        keep = (odom[:, 0] >= max(m2o[0, 0], a.since)) & (odom[:, 0] <= min(m2o[-1, 0], a.until))
        o = odom[keep]
        t = o[:, 0]
        m2o_yaw = np.unwrap(m2o[:, 3])
        m = np.stack([np.interp(t, m2o[:, 0], m2o[:, 1]), np.interp(t, m2o[:, 0], m2o[:, 2]),
                      np.interp(t, m2o[:, 0], m2o_yaw)], -1)
        slam = compose(m, o[:, 1:])
        oyaw, syaw = np.unwrap(o[:, 3]), np.unwrap(slam[:, 2])
        # smoothed velocities from the odom track
        k = max(1, int(round(0.25 / np.median(np.diff(t)))))
        dt = t[k:] - t[:-k]
        w = np.r_[(oyaw[k:] - oyaw[:-k]) / dt, np.zeros(k)]
        hd = 0.5 * (oyaw[k:] + oyaw[:-k])
        v = np.r_[((o[k:, 1] - o[:-k, 1]) * np.cos(hd) + (o[k:, 2] - o[:-k, 2]) * np.sin(hd)) / dt, np.zeros(k)]
        name = os.path.basename(bag.rstrip('/'))
        m2o_hz = (len(m2o) - 1) / (m2o[-1, 0] - m2o[0, 0])
        print(f'{name}: {t[-1] - t[0]:.0f} s analysed, map -> odom {m2o_hz:.0f} Hz')
        for i, j in runs((np.abs(w) > 0.15) & (np.abs(v) < 0.01), t, 4.0):
            j -= 1
            do, ds = oyaw[j] - oyaw[i], syaw[j] - syaw[i]
            xy, th = slam[i:j + 1, :2], syaw[i:j + 1]
            spread = float(np.max(np.hypot(*(xy - xy.mean(0)).T)))
            c, sn, one, zero = np.cos(th), np.sin(th), np.ones_like(th), np.zeros_like(th)
            A = np.r_[np.c_[one, zero, c, -sn], np.c_[zero, one, sn, c]]
            sol, *_ = np.linalg.lstsq(A, np.r_[xy[:, 0], xy[:, 1]], rcond=None)
            rms = float(np.sqrt(np.mean((A @ sol - np.r_[xy[:, 0], xy[:, 1]]) ** 2)))
            spins.append((name, t[i], t[j] - t[i], do, ds, spread, sol[2], sol[3], rms))
        for i, j in runs((np.abs(w) < 0.03) & (v > 0.03), t, 2.0):
            j -= 1
            do = float(np.hypot(*(o[j, 1:3] - o[i, 1:3])))
            ds = float(np.hypot(*(slam[j, :2] - slam[i, :2])))
            dx, dy = slam[j, :2] - slam[i, :2]
            side = float(np.degrees(np.arctan2(dy, dx) - np.mean(syaw[i:j + 1])))
            side = (side + 180) % 360 - 180
            straights.append((name, t[i], t[j] - t[i], do, ds, float(np.degrees(syaw[j] - syaw[i])), side))

    print('\nspin segments (odom yaw / SLAM yaw; spread = max distance of the SLAM base from its mean)')
    print(f'{"bag":6} {"start":>8} {"dur s":>6} {"odom deg":>9} {"SLAM deg":>9} {"ratio":>7} {"spread cm":>9} '
          f'{"d_x cm":>7} {"d_y cm":>7} {"fit rms cm":>10}')
    for name, t0, d, do, ds, sp, dx, dy, rms in spins:
        print(f'{name:6} {t0 % 100000:8.1f} {d:6.1f} {np.degrees(do):9.1f} {np.degrees(ds):9.1f} {do / ds:7.4f} '
              f'{sp * 100:9.1f} {dx * 100:7.1f} {dy * 100:7.1f} {rms * 100:10.1f}')
    if spins:
        tot_o, tot_s = sum(abs(s[3]) for s in spins), sum(abs(s[4]) for s in spins)
        big = [s for s in spins if abs(s[4]) > np.radians(180)]
        print(f'all: odom {np.degrees(tot_o):.0f} deg / SLAM {np.degrees(tot_s):.0f} deg = {tot_o / tot_s:.4f}; '
              f'spins over 180 deg: ' + ', '.join(f'{s[3] / s[4]:.4f}' for s in big))
    print('\nstraight segments (odom distance / SLAM distance)')
    print(f'{"bag":6} {"start":>8} {"dur s":>6} {"odom cm":>8} {"SLAM cm":>8} {"ratio":>7} {"SLAM turn deg":>13} '
          f'{"sideways deg":>12}')
    for name, t0, d, do, ds, turn, side in straights:
        print(f'{name:6} {t0 % 100000:8.1f} {d:6.1f} {do * 100:8.1f} {ds * 100:8.1f} {do / ds:7.4f} {turn:13.1f} '
              f'{side:12.1f}')
    if straights:
        tot_o, tot_s = sum(s[3] for s in straights), sum(s[4] for s in straights)
        sides = np.array([s[6] for s in straights])
        print(f'all: odom {tot_o * 100:.1f} cm / SLAM {tot_s * 100:.1f} cm = {tot_o / tot_s:.4f}; '
              f'sideways median {np.median(sides):+.1f} deg')


if __name__ == '__main__':
    main()
