#!/usr/bin/env python3
"""Make plots and a Markdown report from a gripper_sweep.py run directory (run on the PC).

  python3 tools/gripper_report.py ~/grip_runs/20261203_150000
  python3 tools/gripper_report.py RUN1 RUN2 RUN3 --out ~/grip_runs/report_20261203   # merge runs
  python3 tools/gripper_report.py --selftest

Writes report.md, current_vs_goal.png, position_vs_goal.png, current_timeseries.png into the run dir.
Recommended range per object = lowest 'ok' level .. highest 'ok' level below the first 'crush'.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

SERIES = ['#257de0', '#f47230', '#00b894', '#f2a600', '#ee7fac', '#008a17', '#6a4ce2', '#ec4647']
MARKERS = {'ok': ('o', 'ok (held)'), 'slip': ('^', 'slip / dropped'), 'crush': ('X', 'crushed')}
BLUE_RAMP = ['#84b9f3', '#6aabf1', '#519ced', '#338ced', '#257de0', '#2370cd', '#1b64be', '#1757ac',
             '#0f4a96', '#0e3d7e']
GRID, TEXT2 = '#e6e6e6', '#6b6b6b'


def recommend(rows):
    """rows of one object -> (min_ok_raw, max_ok_raw, slip_levels_above_min_ok) or None."""
    crush = [r['goal_raw'] for r in rows if r['judgment'] == 'crush']
    first_crush = min(crush) if crush else None
    ok = sorted(r['goal_raw'] for r in rows
                if r['judgment'] == 'ok' and (first_crush is None or r['goal_raw'] < first_crush))
    if not ok:
        return None
    odd = sorted(r['goal_raw'] for r in rows if r['judgment'] == 'slip' and r['goal_raw'] > ok[0])
    return ok[0], ok[-1], odd


def read_ts(path):
    with open(path) as f:
        return [(float(r['t_s']), abs(float(r['current_A']))) for r in csv.DictReader(f)]


def load(run):
    """Current is a magnitude here: its sign only follows which way the jaw closes."""
    rows = []
    with open(run / 'trials.csv') as f:
        for r in csv.DictReader(f):
            r['run'] = run
            r['goal_raw'] = int(r['goal_raw'])
            for k in ('goal_A', 'steady_A', 'position'):
                r[k] = float(r[k])
            r['steady_A'] = abs(r['steady_A'])
            ts = run / 'ts' / f'{r["goal_raw"]}_{r["object"]}.csv'
            cur = [c for _, c in read_ts(ts) if c == c] if ts.exists() else []
            r['peak_A'] = max(cur) if cur else float('nan')
            rows.append(r)
    return rows


def style(ax):
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=TEXT2, labelsize=9)


def per_object_plot(out, rows, objects, unit_a, ykey, ylabel, fname, ref_line):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    fig, axes = plt.subplots(1, len(objects), figsize=(4 * len(objects), 3.6), sharey=True, squeeze=False)
    for i, (ax, obj) in enumerate(zip(axes[0], objects)):
        color = SERIES[i % len(SERIES)]
        pts = sorted((r for r in rows if r['object'] == obj), key=lambda r: r['goal_raw'])
        xs = [r['goal_raw'] * unit_a for r in pts]
        ax.plot(xs, [r[ykey] for r in pts], color=color, linewidth=2)
        for r, x in zip(pts, xs):
            m = MARKERS[r['judgment']][0]
            ax.plot(x, r[ykey], m, markersize=9, color=color, markeredgecolor='white', markeredgewidth=2)
        if ref_line and xs:
            hi = max(xs)
            ax.plot([0, hi], [0, hi], '--', color=TEXT2, linewidth=1)
            ax.text(hi, hi, ' steady = goal', color=TEXT2, fontsize=8, va='bottom', ha='right')
        ax.set_title(obj, fontsize=11)
        ax.set_xlabel('Goal Current (A)', color=TEXT2, fontsize=9)
        style(ax)
    axes[0][0].set_ylabel(ylabel, color=TEXT2, fontsize=9)
    handles = [Line2D([], [], marker=m, linestyle='', color=TEXT2, markersize=8, label=lab)
               for m, lab in MARKERS.values()]
    fig.legend(handles=handles, loc='upper center', ncol=3, frameon=False, fontsize=9)
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(out / fname, dpi=150)
    plt.close(fig)


def timeseries_plot(out, rows, objects):
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(1, len(objects), figsize=(4 * len(objects), 3.6), sharey=True, squeeze=False)
    levels = sorted({r['goal_raw'] for r in rows})
    ramp = {lv: BLUE_RAMP[round(i * (len(BLUE_RAMP) - 1) / max(len(levels) - 1, 1))]
            for i, lv in enumerate(levels)}
    for ax, obj in zip(axes[0], objects):
        for lv in levels:
            row = next((r for r in rows if r['object'] == obj and r['goal_raw'] == lv), None)
            path = row['run'] / 'ts' / f'{lv}_{obj}.csv' if row else None
            if not path or not path.exists():
                continue
            data = read_ts(path)
            if data:
                ax.plot(*zip(*data), color=ramp[lv], linewidth=2, label=f'{lv} raw')
        ax.set_title(obj, fontsize=11)
        ax.set_xlabel('time since close command (s)', color=TEXT2, fontsize=9)
        style(ax)
    axes[0][0].set_ylabel('gripper current (A)', color=TEXT2, fontsize=9)
    seen = {}
    for ax in axes[0]:
        for h, lab in zip(*ax.get_legend_handles_labels()):
            seen.setdefault(lab, h)
    labels = sorted(seen, key=lambda s: int(s.split()[0]))
    handles = [seen[lab] for lab in labels]
    if handles:
        fig.legend(handles, labels, loc='upper center', ncol=min(len(labels), 8), frameon=False, fontsize=8)
    fig.tight_layout(rect=(0, 0, 1, 0.88))
    fig.savefig(out / 'current_timeseries.png', dpi=150)
    plt.close(fig)


def report(runs, out):
    import matplotlib
    matplotlib.use('Agg')
    out.mkdir(parents=True, exist_ok=True)
    metas = [json.loads((run / 'meta.json').read_text()) for run in runs]
    rows = [r for run in runs for r in load(run)]
    objects = list(dict.fromkeys(o for m in metas for o in m['objects'] if any(r['object'] == o for r in rows)))
    meta, unit = metas[0], metas[0]['unit_A']
    per_object_plot(out, rows, objects, unit, 'steady_A', 'measured steady current (A)',
                    'current_vs_goal.png', ref_line=True)
    per_object_plot(out, rows, objects, unit, 'position', 'gripper position when held (cmd units)',
                    'position_vs_goal.png', ref_line=False)
    timeseries_plot(out, rows, objects)

    kinds = {'practice': '연습', 'eval': '평가용 단위 시험'}
    lines = [
        f'# 그리퍼 Goal Current 스윕 리포트 ({out.name})', '',
        f'- 구분: **{", ".join(sorted({kinds[m["kind"]] for m in metas}))}** (전체 공정 성공률에 포함하지 않음)',
        f'- 회차: {", ".join(f"`{run.name}`" for run in runs)}, 물품: {", ".join(objects)}',
        f'- 단계(raw): {", ".join(map(str, meta["levels_raw"]))}  (1 raw = {unit * 1000:.2f} mA)',
        f'- 방법: 그리퍼 Operating Mode 5(전류 기반 위치 제어). bringup 1회 실행 후 단계마다 '
        f'`gripper_goal_current` 파라미터 변경(플러그인 로그로 적용 확인) → 열기 → 물체 배치 → '
        f'닫기(명령 {meta["closed"]} = 완전 닫힘) → 닫기 명령 후 {meta["steady_window_s"][0]}~'
        f'{meta["steady_window_s"][1]} s 전류 중앙값(크기)을 정상 전류로 기록 → 손으로 당기기/흔들기 후 사람이 판정. '
        f'찌그러진 물품은 이후 단계 생략.',
        '- 위치는 명령 단위(완전 열림 0.019, 완전 닫힘 −0.010에 tick을 선형 매핑)이며 실제 폭(mm)이 아니다.', '',
        '## 권장 범위', '',
        '| 물품 | 안정 최소 | 안정 최대(찌그러짐 전) | 비고 |', '|---|---|---|---|',
    ]
    for obj in objects:
        rec = recommend([r for r in rows if r['object'] == obj])
        if rec is None:
            lines.append(f'| {obj} | 없음 | 없음 | 안정 판정이 없음 |')
            continue
        lo, hi, odd = rec
        note = f'안정 최소보다 높은 {odd} raw에서 미끄러짐 → 재시험 필요' if odd else ''
        lines.append(f'| {obj} | {lo} raw ({lo * unit:.3f} A) | {hi} raw ({hi * unit:.3f} A) | {note} |')
    capped = [r for r in rows if r['steady_A'] < 0.9 * r['goal_A']]
    if capped:
        cap = max(r['steady_A'] for r in rows)
        lines += ['', '## 주의: 목표 전류에 도달하지 못한 시도', '',
                  f'{len(capped)}개 시도에서 정상 전류가 목표의 90 % 미만이다 (전체 최대 정상 전류 {cap:.3f} A = '
                  f'{cap / unit:.0f} raw). 같은 값에서 평평하게 멈춘다면 Goal Current가 아니라 다른 상한'
                  '(모터 Current Limit·PWM Limit 등)이 힘을 정한 것이므로, 그 시도의 Goal Current 값을 그대로 '
                  '설정 근거로 쓰면 안 된다. 위 권장 범위의 상한도 실제로는 이 값을 넘지 않는다.', '',
                  ', '.join(f'{r["object"]} {r["goal_raw"]}' for r in capped)]
    lines += [
        '', '## 그래프', '',
        '![current vs goal](current_vs_goal.png)', '',
        '정상 전류가 점선(정상 = 목표) 위에 있으면 Goal Current가 쥐는 힘의 상한으로 작동한 것이다. '
        '목표를 올려도 정상 전류가 더 오르지 않고 평평하면, 그 구간에서는 위치 제어 출력(남은 위치 오차 × 게인)이 '
        '목표보다 작아서 Goal Current가 힘을 정하지 않는다. 그 구간의 판정은 Goal Current가 아니라 위치 제어가 낸 힘에 대한 것이다.', '',
        '![position vs goal](position_vs_goal.png)', '',
        '같은 물품에서 Goal Current가 커질수록 위치가 닫힘 쪽으로 가면 물체가 더 눌린 것이다.', '',
        '![current timeseries](current_timeseries.png)', '',
        '## 시도별 기록', '',
        '| Goal (raw) | Goal (A) | 물품 | 정상 전류 (A) | 최대 전류 (A) | 위치 | 판정 | 메모 |',
        '|---|---|---|---|---|---|---|---|',
    ]
    for r in sorted(rows, key=lambda r: (r['object'], r['goal_raw'])):
        lines.append(f'| {r["goal_raw"]} | {r["goal_A"]:.3f} | {r["object"]} | {r["steady_A"]:.3f} | '
                     f'{r["peak_A"]:.3f} | {r["position"]:.4f} | {r["judgment"]} | {r["note"]} |')
    (out / 'report.md').write_text('\n'.join(lines) + '\n')
    print(out / 'report.md')


def selftest():
    rows = [{'goal_raw': g, 'judgment': j} for g, j in
            [(30, 'slip'), (60, 'ok'), (90, 'ok'), (120, 'slip'), (160, 'crush'), (200, 'ok')]]
    assert recommend(rows) == (60, 90, [120]), recommend(rows)
    assert recommend([{'goal_raw': 30, 'judgment': 'crush'}, {'goal_raw': 60, 'judgment': 'ok'}]) is None
    assert recommend([{'goal_raw': 30, 'judgment': 'ok'}]) == (30, 30, [])
    print('selftest ok')


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('runs', nargs='*', type=Path)
    ap.add_argument('--out', type=Path, help='output dir (default: the only run dir)')
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        selftest()
    elif a.runs:
        runs = [r.expanduser() for r in a.runs]
        if len(runs) > 1 and not a.out:
            sys.exit('several runs: give --out')
        report(runs, (a.out or runs[0]).expanduser())
    else:
        sys.exit('give run directories or --selftest')
