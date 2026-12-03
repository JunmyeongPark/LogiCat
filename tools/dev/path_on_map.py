#!/usr/bin/env python3
"""Draw the robot path from a recorded bag on a saved map (PC).

The path is /odom (odom -> base_footprint) moved into the map frame with map -> odom from the bag's /tf
(Cartographer). When the bag has no map -> odom (2026-12-02 run2), the map frame is taken as the robot pose
when Cartographer started (--carto-start, epoch s): Cartographer puts its map origin at the first pose of
the trajectory, so map -> odom = inverse(odom pose at that time); drift after that is not corrected.
Path length is summed in the odom frame (map -> odom corrections are not robot motion).
Usage:  python3 path_on_map.py BAG MAP.yaml OUT.png [--since EPOCH] [--carto-start EPOCH] [--title TEXT]
        [--mark EPOCH:LABEL ...]   (--since: draw from this time, e.g. the spin start; --mark: explore start)
"""
import argparse
import math
import os

import numpy as np
import rosbag2_py
import yaml
from nav_msgs.msg import Odometry
from PIL import Image
from rclpy.serialization import deserialize_message
from tf2_msgs.msg import TFMessage


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/odom', '/tf']))
    odom, m2o = [], []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/odom':
            m = deserialize_message(data, Odometry)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            p = m.pose.pose
            odom.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))
        else:
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
                    m2o.append((t, tr.transform.translation.x, tr.transform.translation.y,
                                yaw_of(tr.transform.rotation)))
    return np.array(sorted(odom)), np.array(sorted(m2o)) if m2o else None


def compose(a, b):
    """a, b: (x, y, yaw) arrays; returns a * b."""
    c, s = np.cos(a[..., 2]), np.sin(a[..., 2])
    return np.stack([a[..., 0] + c * b[..., 0] - s * b[..., 1], a[..., 1] + s * b[..., 0] + c * b[..., 1],
                     a[..., 2] + b[..., 2]], -1)


def invert(a):
    c, s = np.cos(a[2]), np.sin(a[2])
    return np.array([-(c * a[0] + s * a[1]), s * a[0] - c * a[1], -a[2]])


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag')
    ap.add_argument('map')
    ap.add_argument('out')
    ap.add_argument('--carto-start', type=float)
    ap.add_argument('--since', type=float, help='epoch s; earlier poses are not drawn or counted')
    ap.add_argument('--title', default='')
    ap.add_argument('--mark', action='append', default=[])
    a = ap.parse_args()
    odom, m2o = read(a.bag)
    if m2o is not None and len(m2o):
        j = np.clip(np.searchsorted(m2o[:, 0], odom[:, 0]) - 1, 0, len(m2o) - 1)
        pose = compose(m2o[j, 1:], odom[:, 1:])
        how = f'map -> odom from the bag ({len(m2o)} transforms)'
    else:
        if a.carto_start is None:
            raise SystemExit('no map -> odom in the bag: pass --carto-start EPOCH')
        k = int(np.clip(np.searchsorted(odom[:, 0], a.carto_start), 0, len(odom) - 1))
        pose = compose(invert(odom[k, 1:])[None, :], odom[:, 1:])
        how = f'map = odom pose at Cartographer start ({a.carto_start:.0f})'
    if a.since is not None:
        keep = odom[:, 0] >= a.since
        odom, pose = odom[keep], pose[keep]
    step = np.hypot(np.diff(odom[:, 1]), np.diff(odom[:, 2]))
    moving = np.flatnonzero(step > 1e-4)
    print(f'{len(odom)} odom poses; {how}; path {step.sum():.2f} m; moving from {odom[moving[0], 0]:.1f} '
          f'to {odom[moving[-1] + 1, 0]:.1f} (epoch s)' if len(moving) else 'robot did not move')

    meta = yaml.safe_load(open(a.map))
    im = np.array(Image.open(os.path.join(os.path.dirname(a.map), meta['image'])))
    res, (ox, oy) = meta['resolution'], meta['origin'][:2]
    h, w = im.shape
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    if any(f.name == 'NanumGothic' for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family'] = 'NanumGothic'
    plt.rcParams['axes.unicode_minus'] = False
    fig, ax = plt.subplots(figsize=(5.5, 5.5))
    shade = np.where(im < 50, 0.1, np.where(im > 250, 1.0, 0.82))
    ax.imshow(shade, cmap='gray', vmin=0, vmax=1, extent=(ox, ox + w * res, oy, oy + h * res), origin='upper',
              interpolation='nearest')
    ax.plot(pose[:, 0], pose[:, 1], '-', color='#257de0', lw=2, label='주행 경로')
    for m in a.mark:
        t, label = m.split(':', 1)
        k = int(np.clip(np.searchsorted(odom[:, 0], float(t)), 0, len(odom) - 1))
        ax.plot(pose[k, 0], pose[k, 1], 'D', color='#191919', ms=5, zorder=3)
        ax.annotate(label, (pose[k, 0], pose[k, 1]), xytext=(6, 6), textcoords='offset points', fontsize=8)
    ax.plot(pose[0, 0], pose[0, 1], 'o', color='#00b894', ms=9, mec='white', mew=1.5, label='출발', zorder=4)
    ax.plot(pose[-1, 0], pose[-1, 1], 's', color='#f47230', ms=9, mec='white', mew=1.5, label='끝', zorder=4)
    occ = np.argwhere(im < 50)
    xs, ys = ox + (occ[:, 1] + 0.5) * res, oy + (h - occ[:, 0] - 0.5) * res
    pad = 0.15
    ax.set_xlim(xs.min() - pad, xs.max() + pad)
    ax.set_ylim(ys.min() - pad, ys.max() + pad)
    ax.set_aspect('equal')
    ax.set_xlabel('x [m] (지도 좌표)')
    ax.set_ylabel('y [m]')
    ax.set_title(f'{a.title}  경로 {step.sum():.2f} m', fontsize=10)
    ax.legend(fontsize=8, loc='upper center', bbox_to_anchor=(0.5, -0.1), ncol=3, frameon=False)
    fig.tight_layout()
    fig.savefig(a.out, dpi=130, facecolor='white', bbox_inches='tight')
    print('plot ->', a.out)


if __name__ == '__main__':
    main()
