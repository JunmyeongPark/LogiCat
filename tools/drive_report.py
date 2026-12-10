#!/usr/bin/env python3
"""Make graphs and report.md from a drive-verify evidence day folder (run on the PC).

  python3 drive_report.py evidence/2026-12-10

Reads <day>/trials.csv and <day>/data/<test>/ (track_goal_cli.py, latency_probe.py, estop_probe.py output,
or ros2 topic echo --csv files from the first stage-2 runs). Writes the PNGs and report.md into <day>/.
"""
import csv
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

plt.rcParams['font.family'] = ['Noto Sans CJK JP', 'DejaVu Sans']  # Korean labels (the .ttc is named JP in matplotlib, it has Hangul)
plt.rcParams['axes.unicode_minus'] = False

SERIES = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
GRID, TEXT2 = '#e6e6e6', '#6b6b6b'
STATE = {0: '진행', 1: '성공', 2: '실패', 3: '취소'}


def style(ax):
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)


def rows(p):
    with open(p) as f:
        return list(csv.DictReader(f))


def cmd_series(d):
    """-> {topic: [(wall, v, w)]} from cmd.csv (new CLI) or cmd_vel*.csv (ros2 topic echo --csv, no header)."""
    out = {}
    if (d / 'cmd.csv').exists():
        for r in rows(d / 'cmd.csv'):
            out.setdefault(r['topic'], []).append((float(r['wall_time']), float(r['v']), float(r['w'])))
    for name, topic in (('cmd_vel_smoothed.csv', '/cmd_vel_smoothed'), ('cmd_vel.csv', '/cmd_vel')):
        p = d / name
        if topic in out or not p.exists():
            continue
        with open(p) as f:  # sec, nanosec, frame_id, lin x y z, ang x y z (header stamp, not receive time)
            pts = [(int(c[0]) + int(c[1]) * 1e-9, float(c[3]), float(c[8])) for c in csv.reader(f) if len(c) >= 9]
        if pts:
            out[topic] = pts
    return out


def status_marks(d):
    """(wall, label) where a goal changes state; status.csv from the new CLI has wall_time."""
    p = d / 'status.csv'
    if not p.exists():
        return []
    rs = rows(p)
    if not rs or 'wall_time' not in rs[0]:
        return []
    marks, last = [], {}
    for r in rs:
        k = (r['state'], r['detail'])
        if last.get(r['id']) != k:
            last[r['id']] = k
            marks.append((float(r['wall_time']), f"{r['id'][-3:]} {STATE.get(int(r['state']), r['state'])} {r['detail']}".strip()))
    return marks


def plot_cmd(d, png, title):
    cs = cmd_series(d)
    if not any(cs.values()):
        return False
    t0 = min(p[0] for v in cs.values() for p in v)
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8, 4.6), sharex=True)
    for i, (tp, pts) in enumerate(sorted(cs.items(), reverse=True)):
        ls = '-' if tp == '/cmd_vel' else '--'
        a1.plot([p[0] - t0 for p in pts], [p[1] for p in pts], ls, color=SERIES[i], label=tp, linewidth=1.6)
        a2.plot([p[0] - t0 for p in pts], [p[2] for p in pts], ls, color=SERIES[i], label=tp, linewidth=1.6)
    for wt, lab in status_marks(d):
        if wt - t0 > -1:
            for ax in (a1, a2):
                ax.axvline(wt - t0, color=TEXT2, linewidth=0.8, linestyle=':')
            a1.annotate(lab, (wt - t0, a1.get_ylim()[1]), fontsize=7, color=TEXT2, rotation=90, va='top', ha='right')
    a1.set_ylabel('선속도 v (m/s)')
    a2.set_ylabel('각속도 w (rad/s)')
    a2.set_xlabel('시간 (s)')
    a1.set_title(title)
    a1.legend(fontsize=8, frameon=False)
    for ax in (a1, a2):
        style(ax)
    fig.tight_layout()
    fig.savefig(png, dpi=110)
    plt.close(fig)
    return True


def plot_latency(d, png):
    rs = rows(d / 'samples.csv')
    topics = sorted({r['topic'] for r in rs})
    fig, ax = plt.subplots(figsize=(8, 3.2))
    data = [[float(r['age']) * 1e3 for r in rs if r['topic'] == t] for t in topics]
    ax.boxplot(data, vert=False, labels=topics, showfliers=True, whis=(5, 95))
    ax.axvline(500, color=SERIES[7], linestyle='--', linewidth=1)
    ax.text(500, 0.6, ' control 위치 시간 제한 0.5 s', color=SERIES[7], fontsize=8)
    ax.set_xscale('log')
    ax.set_xlabel('PC에서 본 메시지 나이 (ms, 로그 축)  상자 = p25-p75, 수염 = p5-p95')
    ax.set_title('1단계: PC에서 본 메시지 나이 (로봇 정지)')
    style(ax)
    fig.tight_layout()
    fig.savefig(png, dpi=110)
    plt.close(fig)


def plot_path(d, png, title):
    path = [(float(r['x']), float(r['y'])) for r in rows(d / 'path.csv')]
    pose = [(float(r['x']), float(r['y'])) for r in rows(d / 'pose.csv')]
    if len(path) < 2 or not pose:
        return False
    fig, (ax, a2) = plt.subplots(2, 1, figsize=(8, 6), gridspec_kw={'height_ratios': [3, 2]})
    ax.plot(*zip(*path), '--', color=TEXT2, label='경로')
    ax.plot(*zip(*pose), color=SERIES[0], label='로봇 (TF map->base_footprint)')
    xs, ys = zip(*path)
    if min(max(xs) - min(xs), max(ys) - min(ys)) > 0.2:  # equal axes only when the path has a 2-D shape
        ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title(title)
    ax.legend(fontsize=8, frameon=False)
    # signed cross-track error (+ = left of the path) against distance along the path
    seg = list(zip(path[:-1], path[1:]))
    cum = [0.0]
    for (x1, y1), (x2, y2) in seg:
        cum.append(cum[-1] + math.hypot(x2 - x1, y2 - y1))
    along, err = [], []
    for px, py in pose:
        best = None
        for i, ((x1, y1), (x2, y2)) in enumerate(seg):
            dx, dy = x2 - x1, y2 - y1
            L2 = dx * dx + dy * dy or 1e-12
            u = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / L2))
            cx, cy = x1 + u * dx, y1 + u * dy
            d = math.hypot(px - cx, py - cy)
            if best is None or d < best[0]:
                side = 1 if dx * (py - y1) - dy * (px - x1) > 0 else -1
                best = (d, side * d, cum[i] + u * math.sqrt(L2))
        along.append(best[2])
        err.append(best[1] * 100)
    a2.plot(along, err, color=SERIES[0])
    a2.axhline(0, color=TEXT2, linewidth=0.8)
    rmse = math.sqrt(sum(e * e for e in err) / len(err))
    a2.set_title(f'옆 오차 (+ 왼쪽): RMSE {rmse:.2f} cm, 최대 |e| {max(map(abs, err)):.2f} cm', fontsize=9)
    a2.set_xlabel('경로를 따라 간 거리 (m)')
    a2.set_ylabel('옆 오차 (cm)')
    for a_ in (ax, a2):
        style(a_)
    fig.tight_layout()
    fig.savefig(png, dpi=110)
    plt.close(fig)
    return True


def run_numbers(day, t):
    """Numbers of one stage-3 run from its summary.txt, lidar_angle.txt and odom.csv; {} if it has none."""
    import re
    d = day / 'data' / t['data_dir']
    m = re.search(r'run_test\.sh \S+ (\w+) ?(-?[\d.]+)?', t['command']) or re.search(r'^v_normal [\d.]+: (\w+) ?(-?[\d.]+)?', t['command'])
    if not m or not (d / 'summary.txt').exists():
        return {}
    sp = re.search(r'v_normal ([\d.]+)', t['command'])
    out = {'speed': sp.group(1) if sp else '0.08', 'cmd': m.group(1), 'arg': float(m.group(2)) if m.group(2) else None, 'test': t['test'], 'pass': t['pass']}
    txt = (d / 'summary.txt').read_text()
    if (d / 'lidar_angle.txt').exists():
        txt += (d / 'lidar_angle.txt').read_text()
    for key, pat in (('tf_turn', r'turned (-?[\d.]+) rad \(after'), ('tf_move', r'moved ([\d.]+) m, turned [-\d.]+ rad \(after'),
                     ('rmse', r'lateral \(TF vs path\) RMSE ([\d.]+) cm'), ('lmax', r'lateral \(TF vs path\) RMSE [\d.]+ cm  max ([\d.]+) cm'),
                     ('li_turn', r'^turn (-?[\d.]+) rad'), ('li_move', r'\(length ([\d.]+) cm\)')):
        mm = re.search(pat, txt, re.M)
        if mm:
            out[key] = float(mm.group(1))
    if (d / 'odom.csv').exists():
        o = rows(d / 'odom.csv')
        if o:
            out['wheel_move'] = math.hypot(float(o[-1]['x']) - float(o[0]['x']), float(o[-1]['y']) - float(o[0]['y']))
    return out


def plot_summary(day, trials):
    """Three summary graphs over all stage-3 runs. -> [(title, png, caption)]"""
    runs = [r for r in (run_numbers(day, t) for t in trials if t['stage'] in ('3', '4')) if r]
    out = []
    spins = [r for r in runs if r['cmd'] == 'spin' and 'li_turn' in r and 'tf_turn' in r]
    if spins:
        fig, ax = plt.subplots(figsize=(8, 3.8))
        ax.axhspan(-0.03, 0.03, color='#e8f3e8')
        for i, r in enumerate(spins):
            ax.plot(i, abs(r['tf_turn']) - abs(r['arg']), 'o', color=SERIES[0], label='TF (끝나고 2 s 뒤)' if i == 0 else None)
            ax.plot(i, abs(r['li_turn']) - abs(r['arg']), 's', color=SERIES[1], label='LiDAR 스캔 맞춤' if i == 0 else None)
        ax.set_xticks(range(len(spins)), [f"{r['test']}\n{math.degrees(r['arg']):+.0f} deg" for r in spins], rotation=60, fontsize=7)
        ax.set_ylabel('|돈 각도| - |명령 각도| (rad)')
        ax.set_title('3~4단계 제자리 회전 각도 오차 (초록 띠 = 허용 0.03 rad, 0 아래 = 덜 돎)', fontsize=9)
        ax.legend(fontsize=8, frameon=False)
        style(ax)
        fig.tight_layout()
        fig.savefig(day / 'summary_spin.png', dpi=110)
        plt.close(fig)
        out.append(('제자리 회전 각도 오차', 'summary_spin.png',
                    'TF는 거의 모두 허용 띠 안이지만 LiDAR로 재면 180°에서 3~5° 덜 돈다. 두 기준이 2~4° 어긋나서 0.03 rad 판정은 측정 한계에 걸린다.'))
    moves = [r for r in runs if r['cmd'] in ('straight', 'line', 'reverse') and 'li_move' in r and 'tf_move' in r]
    if moves:
        fig, ax = plt.subplots(figsize=(6.4, 5.4))
        top = max(max(r['li_move'] / 100, r['tf_move'], r.get('wheel_move', 0)) for r in moves) * 1.08
        ax.plot([0, top], [0, top], color=TEXT2, linewidth=0.8)
        for r in moves:
            back = r['cmd'] == 'reverse' or (r['arg'] or 0) < 0
            c = SERIES[7] if back else SERIES[0]
            ax.plot(r['tf_move'], r['li_move'] / 100, 'o', color=c)
            if 'wheel_move' in r:
                ax.plot(r['tf_move'], r['wheel_move'], 'x', color=c)
            if back:
                ax.annotate(r['test'], (r['tf_move'], r['li_move'] / 100), fontsize=7, color=c, xytext=(4, 2), textcoords='offset points')
        ax.plot([], [], 'o', color=SERIES[0], label='전진: LiDAR')
        ax.plot([], [], 'x', color=SERIES[0], label='전진: 바퀴')
        ax.plot([], [], 'o', color=SERIES[7], label='후진: LiDAR')
        ax.plot([], [], 'x', color=SERIES[7], label='후진: 바퀴')
        ax.set_xlim(0, top)
        ax.set_ylim(0, top)
        ax.set_aspect('equal')
        ax.set_xlabel('TF(AMCL)가 말한 이동 거리 (m) = control이 쓰는 값')
        ax.set_ylabel('실제 이동 거리 (m)')
        ax.set_title('3~4단계 직선 이동: TF 대 LiDAR·바퀴\n(대각선 위 = TF가 맞음, 위쪽 = TF보다 실제로 더 감)', fontsize=9)
        ax.legend(fontsize=8, frameon=False, loc='upper left')
        style(ax)
        fig.tight_layout()
        fig.savefig(day / 'summary_distance.png', dpi=110)
        plt.close(fig)
        out.append(('직선 이동 거리: TF 대 실제', 'summary_distance.png',
                    '전진은 대각선 근처(서쪽 방향은 바퀴가 8~11 % 더 셈)다. 후진(빨강)은 셋 모두 대각선 훨씬 위다: TF가 실제 후진 거리의 절반쯤만 세서 control이 더 물러난다.'))
    paths = [r for r in runs if r['cmd'] in ('line', 'lshape', 'scurve', 'wp', 'nav', 'reverse') and 'rmse' in r]
    if paths:
        fig, ax = plt.subplots(figsize=(10, 4.2))
        xs = range(len(paths))
        ax.bar([x - 0.2 for x in xs], [r['rmse'] for r in paths], 0.4, color=SERIES[0], label='RMSE')
        ax.bar([x + 0.2 for x in xs], [r['lmax'] for r in paths], 0.4, color=SERIES[1], label='최대')
        ax.axhline(1.0, color=SERIES[0], linestyle='--', linewidth=1)
        ax.axhline(2.5, color=SERIES[1], linestyle='--', linewidth=1)
        ax.set_xticks(list(xs), [f"{r['test']}\n({r['cmd']}, {r['speed']})" for r in paths], rotation=45, fontsize=7)
        ax.set_ylabel('옆 오차 (cm, TF 기준)')
        ax.set_title('3~4단계 경로 추종 (점선 = 기준 RMSE 약 1 cm, 최대 약 2.5 cm)', fontsize=9)
        ax.legend(fontsize=8, frameon=False)
        style(ax)
        fig.tight_layout()
        fig.savefig(day / 'summary_tracking.png', dpi=110)
        plt.close(fig)
        out.append(('경로 추종 옆 오차', 'summary_tracking.png',
                    '직선·S자는 0.20 m/s까지 기준 안이다(v20_line150_1의 최대 3.4 cm는 멈춘 뒤 AMCL이 TF를 민 값). Nav2 경로(nav)는 0.08에서도 세 번 중 한 번만 기준 안이고, 0.15·0.20에서는 최대 4~6 cm다. scurve_1은 시작부터 38° 어긋난 시험 경로 탓. reverse는 TF 기준으로는 작지만 TF 자체가 틀렸다(위 그래프).'))
    return out


def main(day):
    day = Path(day)
    trials = rows(day / 'trials.csv')
    figs = []
    for t in trials:
        d = day / 'data' / t['data_dir']
        name = t['data_dir']
        if (d / 'samples.csv').exists():
            plot_latency(d, day / f'{name}.png')
            figs.append((t, f'{name}.png'))
        elif (d / 'path.csv').exists() and plot_path(d, day / f'{name}_xy.png', f"{t['stage']}단계 {t['test']}: 경로와 로봇"):
            figs.append((t, f'{name}_xy.png'))
        if plot_cmd(d, day / f'{name}_cmd.png', f"{t['stage']}단계 {t['test']}: 속도 명령 (control 출력 → collision_monitor 뒤)"):
            figs.append((t, f'{name}_cmd.png'))
    lines = [f'# 주행 control 실물 검증 리포트 ({day.name})', '',
             '근거 원본: `data/<시험>/`, 설정·버전: `meta/`, 노드 로그: `logs/`. 이 파일과 그래프는 '
             '`drive_report.py`로 원본에서 다시 만든다.', '',
             '## 요약 그래프', '']
    for title, png, cap in plot_summary(day, trials):
        lines += [f'### {title}', '', f'![{png}]({png})', '', cap, '']
    lines += ['## 시험별 결과', '',
             '| 단계 | 시험 | 기대 | 결과 (TF·control 기록) | 따로 확인 (눈·LiDAR) | 통과 | 메모 |', '|---|---|---|---|---|---|---|']
    for t in trials:
        lines.append(f"| {t['stage']} | {t['test']} | {t['expected']} | {t['result']} | {t['human_check']} | "
                     f"{t['pass']} | {t['note']} |")
    lines += ['', '## 그래프', '']
    for t, png in figs:
        lines += [f"### {t['stage']}단계 {t['test']}", '', f'![{png}]({png})', '']
    (day / 'report.md').write_text('\n'.join(lines) + '\n')
    print(f'{day}/report.md, {len(figs)} graphs')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
