#!/usr/bin/env python3
"""Read-only: run explore_lite's frontier search on the live costmap without starting exploration.

Reproduces m-explore-ros2 326cf8a (frontier_search.cpp): the costmap topic explore reads (OccupancyGrid,
translated like costmap_client.cpp), BFS over 4-neighbours from the free cell nearest the robot through
cells with cost <= the current cell, frontier cell = unknown cell with a free 4-neighbour, clusters grown
over 8-neighbours, kept when size * resolution >= min_frontier_size, cost = potential_scale *
min_distance * resolution - gain_scale * size * resolution.

Also reports what a finer grid changes: unknown "holes" inside the seen free area (cells between LiDAR
rays that no ray crossed) and the /map values on walls (the global costmap marks a cell lethal only at
>= lethal_cost_threshold, 65).

Writes a PNG (scale x4): white free, grey unknown, black lethal, red kept frontier, orange frontier
cluster below min_frontier_size, blue x centroid (the goal explore would send), green robot.
Usage (PC, robot domain):  python3 frontier_check.py OUT.png [--min-size 0.35] [--potential 20] [--gain 1]
"""
import argparse
import math
import time
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from PIL import Image, ImageDraw
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener

FREE, LETHAL, UNKNOWN = 0, 254, 255


def translate(data):
    """costmap_client.cpp translation table: 0 -> 0, 1..98 -> 1..252, 99 -> 253, 100 -> 254, -1 -> 255."""
    d = np.asarray(data, dtype=np.int16)
    out = np.empty(d.shape, dtype=np.uint8)
    mid = (d >= 1) & (d <= 98)
    out[mid] = (1 + (251 * (d[mid] - 1)) // 97).astype(np.uint8)
    out[d == 0] = 0
    out[d == 99] = 253
    out[d == 100] = 254
    out[d < 0] = 255
    return out


def frontiers(cost, w, h, start, res, origin, robot_xy):
    def n4(i):
        x, y = i % w, i // w
        if x > 0: yield i - 1
        if x < w - 1: yield i + 1
        if y > 0: yield i - w
        if y < h - 1: yield i + w

    def n8(i):
        x, y = i % w, i // w
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if (dx or dy) and 0 <= x + dx < w and 0 <= y + dy < h:
                    yield i + dy * w + dx

    def world(i):
        return origin[0] + (i % w + 0.5) * res, origin[1] + (i // w + 0.5) * res

    flag = np.zeros(w * h, bool)

    def is_new(i):
        return cost[i] == UNKNOWN and not flag[i] and any(cost[n] == FREE for n in n4(i))

    # nearestCell(FREE): BFS from the robot cell for the first free cell
    q, seen = deque([start]), {start}
    begin = None
    while q:
        i = q.popleft()
        if cost[i] == FREE:
            begin = i
            break
        for n in n4(i):
            if n not in seen:
                seen.add(n); q.append(n)
    if begin is None:
        return [], 0
    visited = np.zeros(w * h, bool)
    visited[begin] = True
    q = deque([begin])
    found, free_reached = [], 0
    while q:
        i = q.popleft()
        free_reached += cost[i] == FREE
        for n in n4(i):
            if cost[n] <= cost[i] and not visited[n]:
                visited[n] = True
                q.append(n)
            elif is_new(n):
                flag[n] = True
                cells, cx, cy, dmin = [n], 0.0, 0.0, math.inf
                size = 1
                bq = deque([n])
                while bq:
                    j = bq.popleft()
                    for m in n8(j):
                        if is_new(m):
                            flag[m] = True
                            wx, wy = world(m)
                            cells.append(m); size += 1; cx += wx; cy += wy
                            dmin = min(dmin, math.hypot(wx - robot_xy[0], wy - robot_xy[1]))
                            bq.append(m)
                found.append({'cells': cells, 'size': size, 'centroid': (cx / size, cy / size),
                              'min_distance': dmin})
    return found, free_reached


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('png')
    ap.add_argument('--topic', default='/global_costmap/static_layer')
    ap.add_argument('--min-size', type=float, default=0.35)
    ap.add_argument('--potential', type=float, default=20.0)
    ap.add_argument('--gain', type=float, default=1.0)
    ap.add_argument('--lethal', type=int, default=65)
    a = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('frontier_check')
    tf = Buffer()
    TransformListener(tf, node)
    grids = {}
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid, a.topic, lambda m: grids.__setitem__('cost', m), qos)
    node.create_subscription(OccupancyGrid, '/map', lambda m: grids.__setitem__('map', m), qos)
    deadline = time.monotonic() + 20
    robot = None
    while time.monotonic() < deadline and (len(grids) < 2 or robot is None):
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            t = tf.lookup_transform('map', 'base_link', rclpy.time.Time())
            robot = (t.transform.translation.x, t.transform.translation.y)
        except Exception:  # noqa: BLE001
            pass
    if 'cost' not in grids or robot is None:
        print(f'ERROR: {a.topic} or map->base_link missing ({list(grids)}, robot {robot})')
        return 1

    g = grids['cost']
    w, h, res = g.info.width, g.info.height, g.info.resolution
    origin = (g.info.origin.position.x, g.info.origin.position.y)
    cost = translate(g.data)
    rx, ry = int((robot[0] - origin[0]) / res), int((robot[1] - origin[1]) / res)
    found, free_reached = frontiers(cost, w, h, ry * w + rx, res, origin, robot)
    kept = [f for f in found if f['size'] * res >= a.min_size]
    for f in kept:
        f['cost'] = a.potential * f['min_distance'] * res - a.gain * f['size'] * res
    kept.sort(key=lambda f: f['cost'])

    print(f'{a.topic}: {w} x {h} cells @ {res:.3f} m; robot ({robot[0]:+.2f}, {robot[1]:+.2f}); '
          f'free cells reached {free_reached}')
    print(f'frontier clusters: {len(found)} total, {len(kept)} kept (>= {a.min_size} m), '
          f'{len(found) - len(kept)} below; cluster sizes [m]: '
          f'{sorted((round(f["size"] * res, 2) for f in found), reverse=True)[:25]}')
    for k, f in enumerate(kept):
        print(f'  #{k} size {f["size"] * res:.2f} m ({f["size"]} cells), centroid ({f["centroid"][0]:+.2f}, '
              f'{f["centroid"][1]:+.2f}), min dist {f["min_distance"]:.2f} m, cost {f["cost"]:+.2f}')

    # unknown holes inside seen free space: unknown cells with >= 3 free 4-neighbours
    c2 = cost.reshape(h, w)
    unk = c2 == UNKNOWN
    free = c2 == FREE
    nfree = np.zeros_like(c2, dtype=np.int8)
    nfree[1:, :] += free[:-1, :]; nfree[:-1, :] += free[1:, :]; nfree[:, 1:] += free[:, :-1]; nfree[:, :-1] += free[:, 1:]
    holes = unk & (nfree >= 3)
    print(f'unknown cells with >= 3 free neighbours (ray-gap holes): {int(holes.sum())}; '
          f'all frontier cells: {sum(len(f["cells"]) for f in found)}')

    if 'map' in grids:
        m = np.asarray(grids['map'].data, dtype=np.int16)
        occ = m[m >= 50]
        bins = [(50, 64), (65, 74), (75, 89), (90, 100)]
        hist = ', '.join(f'{lo}-{hi}: {int(((occ >= lo) & (occ <= hi)).sum())}' for lo, hi in bins)
        print(f'/map cells >= 50 (wall candidates): {occ.size}; {hist}; '
              f'lethal (>= {a.lethal}) share {((occ >= a.lethal).sum() / max(occ.size, 1)):.0%}')
        print(f'/map known cells: {(m >= 0).sum()}, free (< 25): {((m >= 0) & (m < 25)).sum()}, '
              f'unknown: {(m < 0).sum()}')

    img = np.full((h, w, 3), 128, np.uint8)
    img[c2 == FREE] = (255, 255, 255)
    img[(c2 > FREE) & (c2 < UNKNOWN)] = (200, 200, 200)
    img[c2 >= 253] = (0, 0, 0)
    img[c2 == UNKNOWN] = (128, 128, 128)
    flat = img.reshape(-1, 3)
    for f in found:
        flat[f['cells']] = (255, 0, 0) if f['size'] * res >= a.min_size else (255, 150, 0)
    img = np.flipud(img)  # row 0 = bottom of the map
    s = 4
    pil = Image.fromarray(img).resize((w * s, h * s), Image.NEAREST)
    d = ImageDraw.Draw(pil)

    def px(x, y):
        return (x - origin[0]) / res * s, (h - (y - origin[1]) / res) * s

    for f in kept:
        cx, cy = px(*f['centroid'])
        d.line((cx - 6, cy - 6, cx + 6, cy + 6), fill=(0, 0, 255), width=2)
        d.line((cx - 6, cy + 6, cx + 6, cy - 6), fill=(0, 0, 255), width=2)
    bx, by = px(*robot)
    d.ellipse((bx - 6, by - 6, bx + 6, by + 6), outline=(0, 160, 0), width=3)
    pil.save(a.png)
    print(f'image: {a.png}')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
