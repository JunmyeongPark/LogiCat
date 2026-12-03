#!/usr/bin/env python3
"""Planning time of /compute_path_to_pose on a saved map, with the same start / goal pairs every run.

The pairs come from the map file: known free cells at least --clearance (0.30 m; the footprint's far corner is
0.263 m from base_link) from any occupied or unknown cell, start and goal at least --min-dist (0.8 m) apart,
random headings, fixed --seed. use_start = true, so the robot pose is not used. Prints each plan (planning_time
measured by the planner server, round trip, path length, result) and the median / 90 % / max; --csv appends rows.

  plan_bench.py MAP.yaml [--pairs 30] [--planner GridBased] [--label TEXT] [--csv FILE] [--limit 2.0]
Needs Nav2's planner_server with MAP on /map (pi_plan_bench.sh, nav2_mock_rig.sh). Nothing moves.
--limit is the state machine's planning limit (docs/state-machine-design.md 9.4: 2 s); plans slower than it, and
failures (a Smac timeout ends as "no valid path"), are counted separately. Pure Python (no numpy): runs on the Pi.
"""
import argparse
import math
import random
import statistics
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose
from rclpy.action import ActionClient


def load_map(yaml_path):
    """Return (rows of 'free' / 'blocked' flags with row 0 at the bottom, resolution, origin x, origin y)."""
    meta = {}
    for line in Path(yaml_path).read_text().splitlines():
        if ':' in line:
            k, v = line.split(':', 1)
            meta[k.strip()] = v.strip()
    res = float(meta['resolution'])
    ox, oy = [float(v) for v in meta['origin'].strip('[]').split(',')[:2]]
    negate = int(meta.get('negate', 0))
    free_t, occ_t = float(meta.get('free_thresh', 0.196)), float(meta.get('occupied_thresh', 0.65))
    data = (Path(yaml_path).parent / meta['image']).read_bytes()
    assert data[:2] == b'P5', 'only binary PGM maps'
    fields, i = [], 2
    while len(fields) < 3:  # width, height, maxval (skip comments)
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        fields.append(int(data[i:j]))
        i = j
    w, h, maxval = fields
    pix = data[i + 1:i + 1 + w * h]
    free = []
    for r in range(h - 1, -1, -1):  # image row 0 is the top of the map
        row = []
        for c in range(w):
            v = pix[r * w + c] / maxval
            occ = v if negate else 1.0 - v
            row.append(occ < free_t)  # unknown and occupied both count as blocked
        free.append(row)
    return free, res, ox, oy


def clearance_cells(free):
    """Approximate distance (cells) from each cell to the nearest blocked cell: two-pass chamfer 1 / sqrt(2)."""
    h, w = len(free), len(free[0])
    inf = float('inf')
    d = [[0.0 if not free[y][x] else inf for x in range(w)] for y in range(h)]
    s2 = math.sqrt(2.0)
    for y in range(h):
        for x in range(w):
            for dx, dy, c in ((-1, 0, 1.0), (0, -1, 1.0), (-1, -1, s2), (1, -1, s2)):
                xx, yy = x + dx, y + dy
                if 0 <= xx < w and 0 <= yy < h and d[yy][xx] + c < d[y][x]:
                    d[y][x] = d[yy][xx] + c
    for y in range(h - 1, -1, -1):
        for x in range(w - 1, -1, -1):
            for dx, dy, c in ((1, 0, 1.0), (0, 1, 1.0), (1, 1, s2), (-1, 1, s2)):
                xx, yy = x + dx, y + dy
                if 0 <= xx < w and 0 <= yy < h and d[yy][xx] + c < d[y][x]:
                    d[y][x] = d[yy][xx] + c
    return d


def make_pairs(map_yaml, n, clearance, min_dist, seed):
    free, res, ox, oy = load_map(map_yaml)
    d = clearance_cells(free)
    cells = [(x, y) for y in range(len(d)) for x in range(len(d[0])) if d[y][x] * res >= clearance]
    if len(cells) < 2:
        raise SystemExit(f'ERROR: no free cells with {clearance} m clearance in {map_yaml}')
    rng = random.Random(seed)
    pairs = []
    for _ in range(n * 200):
        if len(pairs) == n:
            break
        (x1, y1), (x2, y2) = rng.choice(cells), rng.choice(cells)
        if math.hypot(x2 - x1, y2 - y1) * res < min_dist:
            continue
        pairs.append(((ox + (x1 + 0.5) * res, oy + (y1 + 0.5) * res, rng.uniform(-math.pi, math.pi)),
                      (ox + (x2 + 0.5) * res, oy + (y2 + 0.5) * res, rng.uniform(-math.pi, math.pi))))
    return pairs, len(cells)


def pose(msg, x, y, yaw):
    msg.header.frame_id = 'map'
    msg.pose.position.x, msg.pose.position.y = x, y
    msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)


def plan(node, client, s, g, planner, timeout):
    """One ComputePathToPose call: (status, error code, error text, planning_time s, round trip s, length m, poses)."""
    goal = ComputePathToPose.Goal()
    pose(goal.start, *s)
    pose(goal.goal, *g)
    goal.planner_id, goal.use_start = planner, True
    t0 = time.monotonic()
    send = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send, timeout_sec=timeout)
    handle = send.result()
    status, code, msg, plan_t, length, n = 'rejected', 0, '', math.nan, math.nan, 0
    if handle is not None and handle.accepted:
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res, timeout_sec=timeout)
        if res.done():
            r = res.result()
            status = 'succeeded' if r.status == GoalStatus.STATUS_SUCCEEDED else 'failed'
            code, msg = r.result.error_code, r.result.error_msg
            plan_t = r.result.planning_time.sec + r.result.planning_time.nanosec * 1e-9
            p = r.result.path.poses
            n = len(p)
            length = sum(math.hypot(p[i + 1].pose.position.x - p[i].pose.position.x,
                                    p[i + 1].pose.position.y - p[i].pose.position.y) for i in range(n - 1))
        else:
            status = 'timeout'
            handle.cancel_goal_async()
    return status, code, msg, plan_t, time.monotonic() - t0, length, n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('map')
    ap.add_argument('--pairs', type=int, default=30)
    ap.add_argument('--clearance', type=float, default=0.30)
    ap.add_argument('--min-dist', type=float, default=0.8)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--planner', default='GridBased')
    ap.add_argument('--timeout', type=float, default=10.0)
    ap.add_argument('--limit', type=float, default=2.0)
    ap.add_argument('--label', default='')
    ap.add_argument('--csv')
    a = ap.parse_args()
    pairs, ncells = make_pairs(a.map, a.pairs, a.clearance, a.min_dist, a.seed)
    print(f'{Path(a.map).name}: 여유 {a.clearance} m 이상인 칸 {ncells}개, 쌍 {len(pairs)}개 (seed {a.seed})')

    rclpy.init()
    node = rclpy.create_node('plan_bench')
    client = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
    if not client.wait_for_server(timeout_sec=30.0):
        raise SystemExit('ERROR: compute_path_to_pose 액션 서버 없음')
    # Warm-up, not counted: right after Nav2 starts the global costmap may not have the map yet (start / goal
    # "outside map"). Retry the first pair until it gets any other answer.
    end = time.monotonic() + 30.0
    while True:
        status, code, msg, plan_t, wall, _, _ = plan(node, client, *pairs[0], a.planner, a.timeout)
        if code not in (ComputePathToPose.Result.START_OUTSIDE_MAP, ComputePathToPose.Result.GOAL_OUTSIDE_MAP) \
                or time.monotonic() > end:
            break
        time.sleep(1.0)
    print(f'준비 계획 (세지 않음): {status}{f" {code} {msg}" if code else ""}, 계산 {plan_t * 1e3:.1f} ms, '
          f'왕복 {wall * 1e3:.1f} ms')

    times, fails, fail_walls = [], 0, []
    rows = []
    for k, (s, g) in enumerate(pairs):
        status, code, msg, plan_t, wall, length, n = plan(node, client, s, g, a.planner, a.timeout)
        if status == 'succeeded':
            times.append(plan_t)
        else:
            fails += 1
            fail_walls.append(wall)
        print(f'{k + 1:2d} ({s[0]:+.2f},{s[1]:+.2f},{math.degrees(s[2]):+4.0f}°) -> ({g[0]:+.2f},{g[1]:+.2f},'
              f'{math.degrees(g[2]):+4.0f}°): {status}{f" {code} {msg}" if code else ""}, 계산 {plan_t * 1e3:.1f} ms, '
              f'왕복 {wall * 1e3:.1f} ms, {length:.2f} m, {n}점')
        rows.append((f'{time.time():.2f}', a.label, a.planner, Path(a.map).name, k + 1, *(f'{v:.3f}' for v in (*s, *g)),
                     status, code, msg.replace(',', ';'), f'{plan_t:.4f}', f'{wall:.4f}', f'{length:.3f}', n))
    head = f'요약 [{a.label or a.planner}] {Path(a.map).name}: 성공 {len(times)}/{len(pairs)}'
    if times:
        ts = sorted(times)
        p90 = ts[min(len(ts) - 1, int(math.ceil(0.9 * len(ts))) - 1)]
        slow = sum(1 for t in ts if t > a.limit)
        head += (f', 계산 시간 중앙값 {statistics.median(ts) * 1e3:.1f} ms, 90 % {p90 * 1e3:.1f} ms, '
                 f'최대 {ts[-1] * 1e3:.1f} ms, {a.limit:g} s 초과 {slow}개')
    if fail_walls:
        head += f', 실패 {fails}개 (왕복 최대 {max(fail_walls) * 1e3:.0f} ms)'
    print(head)
    if a.csv:
        new = not Path(a.csv).exists()
        with open(a.csv, 'a') as f:
            if new:
                f.write('epoch,label,planner,map,pair,sx,sy,syaw,gx,gy,gyaw,status,error_code,error_msg,plan_s,'
                        'wall_s,path_m,poses\n')
            for r in rows:
                f.write(','.join(str(v) for v in r) + '\n')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if fails == 0 else 1


if __name__ == '__main__':
    raise SystemExit(main())
