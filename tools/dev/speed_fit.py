#!/usr/bin/env python3
"""Fit commanded vs actual wheel speed from a speed_sweep.py CSV (PC).

Speeds come from differentiating the odom pose (diff_drive's odom twist is a rolling mean, which would
blur the response): forward speed = displacement along the heading / dt, turn rate = unwrapped yaw / dt.
Per setpoint:
  steady state  mean speed over the last half of the hold
  step response first order plus dead time, v(t) = K (1 - exp(-(t - td) / tau)) for t > td, fitted on the
                hold; t = 0 when the first new command was sent (CSV column t_step; files without it
                fall back to the first odom row of the segment, which reads up to one odom period late)
  sent          what the driver hands OpenCR: whole 0.01 units after the wheel round trip, rounded (driver
                since 2026-12-02 evening, std::lround) or truncated (--driver trunc: int(value * 100), older sweeps)
                (opencr.cpp set_wheel_velocities, wheels_reversed, separation 0.287 vs 0.288)
  pred          what odom reads if the wheels track exactly: sent, then OpenCR's wheel speeds (separation
                0.287) truncated to whole Dynamixel velocity units (0.229 rpm = 0.79 mm/s), read back by
                diff_drive (separation 0.288). Matched the 2026-12-02 sweep within 0.0007 m/s, 0.007 rad/s.
Per group (forward, reverse, left, right): least-squares line actual = a * cmd + b.
Plot (OUT.png): actual / command against the command size with the pred model, and the step responses.
Usage:  python3 speed_fit.py SWEEP.csv [OUT.png] [--driver round|trunc]   (default round; trunc for sweeps
        taken before the 2026-12-02 evening driver change, e.g. speed_sweep_20261202.csv)
"""
import os
import sys

import numpy as np
from scipy.optimize import curve_fit

R, SEP_CTRL, SEP_DRV = 0.033, 0.288, 0.287
DXL_UNIT = 0.229 * 2 * np.pi / 60 * R  # m/s per Dynamixel velocity unit
C_A, C_B, INK2, REF = '#257de0', '#f47230', '#666666', '#bbbbbb'
DRIVER = 'round'


def driver_units(x):
    """The driver's conversion to OpenCR's 0.01 units: std::lround (half away from zero) or int() truncation."""
    x = np.asarray(x) * 100
    return (np.trunc(x) if DRIVER == 'trunc' else np.sign(x) * np.floor(np.abs(x) + 0.5)) / 100


def sent(v, w):
    """The (v, w) OpenCR receives for a /cmd_vel (v, w), per the driver."""
    lw, rw = -(v - w * SEP_CTRL / 2) / R, -(v + w * SEP_CTRL / 2) / R  # diff_drive, then wheels_reversed
    lv, rv = lw * R, rw * R
    return -driver_units((rv + lv) / 2), -driver_units((rv - lv) / SEP_DRV)


def predicted(v, w):
    """The (v, w) odom reads for a /cmd_vel (v, w) if the wheels reach OpenCR's whole-unit targets."""
    sv, sw = sent(v, w)
    lw = np.trunc((sv - sw * SEP_DRV / 2) / DXL_UNIT) * DXL_UNIT
    rw = np.trunc((sv + sw * SEP_DRV / 2) / DXL_UNIT) * DXL_UNIT
    return (lw + rw) / 2, (rw - lw) / SEP_CTRL


def fopdt(t, k, tau, td):
    return np.where(t > td, k * (1 - np.exp(-(t - td) / tau)), 0.0)


def segment_speed(t, x, y, yaw, kind):
    if kind == 'w':
        q = np.unwrap(yaw)
        return 0.5 * (t[1:] + t[:-1]), np.diff(q) / np.diff(t)
    ym = 0.5 * (yaw[1:] + yaw[:-1])
    ds = np.diff(x) * np.cos(ym) + np.diff(y) * np.sin(ym)
    return 0.5 * (t[1:] + t[:-1]), ds / np.diff(t)


def big(r):
    return abs(r['cmd']) >= (0.05 if r['kind'] == 'v' else 0.2)


def main():
    global DRIVER
    args = sys.argv[1:]
    if '--driver' in args:
        i = args.index('--driver')
        DRIVER = args[i + 1] if i + 1 < len(args) else ''
        del args[i:i + 2]
    if not args or DRIVER not in ('round', 'trunc'):
        sys.exit(__doc__)
    d = np.genfromtxt(args[0], delimiter=',', names=True)
    out_png = args[1] if len(args) > 1 else None
    rows = []
    for k in np.unique(d['seg'][d['seg'] >= 0]).astype(int):
        m = d['seg'] == k
        # include the last resting row before the step so the first difference spans the step start
        idx = np.flatnonzero(m)
        if idx[0] > 0:
            idx = np.r_[idx[0] - 1, idx]
        s = d[idx]
        v_cmd, w_cmd = float(d['v_cmd'][m][0]), float(d['w_cmd'][m][0])
        kind = 'v' if v_cmd != 0 else 'w'
        cmd = v_cmd if kind == 'v' else w_cmd
        t0 = float(d['t_step'][m][0]) if 't_step' in d.dtype.names else d['t'][m][0]
        tm, spd = segment_speed(s['t'] - t0, s['x'], s['y'], s['yaw'], kind)
        hold = tm[-1]
        late = tm > hold / 2
        ss = float(np.mean(spd[late])) if late.any() else float('nan')
        j = 0 if kind == 'v' else 1
        snt, prd = float(sent(v_cmd, w_cmd)[j]), float(predicted(v_cmd, w_cmd)[j])
        try:
            p, _ = curve_fit(fopdt, tm, spd, p0=(ss, 0.1, 0.05),
                             bounds=([-3, 0.005, 0.0], [3, 3.0, 0.6]), maxfev=20000)
            rms = float(np.sqrt(np.mean((fopdt(tm, *p) - spd) ** 2)))
        except (RuntimeError, ValueError):
            p, rms = (float('nan'),) * 3, float('nan')
        group = {('v', True): 'forward', ('v', False): 'reverse',
                 ('w', True): 'left', ('w', False): 'right'}[(kind, cmd > 0)]
        rows.append(dict(seg=k, group=group, kind=kind, cmd=cmd, sent=snt, pred=prd, ss=ss, k=p[0], tau=p[1],
                         td=p[2], rms=rms, tm=tm, spd=spd))

    print(f'{"group":8} {"cmd":>7} {"sent":>6} {"pred":>7} {"actual":>7} {"act/cmd":>7} {"act/pred":>8} '
          f'{"tau s":>6} {"dead s":>6} {"t63 s":>6}')
    for r in rows:
        unit = 'm/s' if r['kind'] == 'v' else 'rad/s'
        ratio_p = r['ss'] / r['pred'] if r['pred'] else float('nan')
        print(f'{r["group"]:8} {r["cmd"]:+7.3f} {r["sent"]:+6.2f} {r["pred"]:+7.4f} {r["ss"]:+7.4f} '
              f'{r["ss"] / r["cmd"]:7.2f} {ratio_p:8.3f} {r["tau"]:6.3f} {r["td"]:6.3f} {r["tau"] + r["td"]:6.3f}  '
              f'{unit}')
    print()
    fits = {}
    for g in ('forward', 'reverse', 'left', 'right'):
        rs = [r for r in rows if r['group'] == g and np.isfinite(r['ss'])]
        if len(rs) < 2:
            continue
        c, a = np.array([r['cmd'] for r in rs]), np.array([r['ss'] for r in rs])
        sl, ic = np.polyfit(c, a, 1)
        res = a - (sl * c + ic)
        r2 = 1 - np.sum(res ** 2) / np.sum((a - a.mean()) ** 2) if len(rs) > 2 else float('nan')
        taus = np.array([r['tau'] for r in rs if big(r)])
        tds = np.array([r['td'] for r in rs if big(r)])
        fits[g] = (sl, ic)
        print(f'{g:8} actual = {sl:.3f} * cmd {ic:+.4f}  (R^2 {r2:.4f}, n {len(rs)}, max |residual| '
              f'{np.max(np.abs(res)):.4f}); tau median {np.median(taus) if len(taus) else float("nan"):.3f} s, '
              f'dead time median {np.median(tds) if len(tds) else float("nan"):.3f} s')
    if out_png:
        plot(rows, fits, float(np.median(np.diff(d['t']))), os.path.basename(args[0]), out_png)


def plot(rows, fits, odom_period, name, out_png):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    from matplotlib.ticker import NullLocator
    if any(f.name == 'NanumGothic' for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family'] = 'NanumGothic'
    plt.rcParams['axes.unicode_minus'] = False
    fig, ax = plt.subplots(1, 3, figsize=(17, 6.0))
    panels = (('v', ('forward', 'reverse'), ('직진', '후진'), 'm/s', 0.08, '탐색 속도 0.08',
               [0.01, 0.02, 0.05, 0.1, 0.2], '직진·후진: 실제 속도 / 명령'),
              ('w', ('left', 'right'), ('좌회전', '우회전'), 'rad/s', 0.4, '탐색 회전 0.4',
               [0.025, 0.05, 0.1, 0.2, 0.5, 1, 1.82], '회전: 실제 각속도 / 명령'))
    for a, (kind, groups, names, unit, op, op_label, ticks, title) in zip(ax[:2], panels):
        rs = [r for r in rows if r['kind'] == kind and np.isfinite(r['ss'])]
        if not rs:
            continue
        mags = np.array([abs(r['cmd']) for r in rs])
        grid = np.geomspace(mags.min(), mags.max() * 1.05, 1500)
        model = np.array([predicted(g, 0.0)[0] if kind == 'v' else predicted(0.0, g)[1] for g in grid]) / grid
        a.axhline(1.0, color=REF, lw=1, zorder=1)
        a.axvline(op, color=REF, lw=1, ls=':', zorder=1)
        a.text(op * 1.04, 1.055, op_label, color=INK2, fontsize=8, va='top')
        a.plot(grid, model, color='#9a9a9a', lw=1, zorder=2,
               label=f'예측 (드라이버 0.01 단위 {"내림" if DRIVER == "trunc" else "반올림"} + 모터 0.229 rpm 단위 내림)')
        for g, gname, col in zip(groups, names, (C_A, C_B)):
            gr = [r for r in rs if r['group'] == g]
            if not gr:
                continue
            lab = f'{gname} 측정' + (f' (직선 맞춤 {fits[g][0]:.3f}×명령 {fits[g][1]:+.4f})' if g in fits else '')
            a.plot([abs(r['cmd']) for r in gr], [r['ss'] / r['cmd'] for r in gr], 'o', color=col, ms=7,
                   mec='white', mew=1.2, zorder=3, label=lab)
        shown = set()
        for r in sorted(rs, key=lambda r: r['ss'] / r['cmd']):
            c = abs(r['cmd'])
            if r['ss'] / r['cmd'] < 0.9 and c not in shown:
                shown.add(c)
                a.annotate(f'{c:g} → {abs(r["sent"]):g} 전송', (c, r['ss'] / r['cmd']), xytext=(8, -4),
                           textcoords='offset points', fontsize=8, color=INK2)
        a.set_xscale('log')
        a.set_xticks(ticks)
        a.set_xticklabels([f'{t:g}' for t in ticks])
        a.xaxis.set_minor_locator(NullLocator())
        a.set_xlabel(f'명령 크기 [{unit}] (로그 눈금)')
        a.set_ylabel('정상 상태 실제 / 명령')
        ratios = [r['ss'] / r['cmd'] for r in rs]
        a.set_ylim(min(0.55, min(ratios) - 0.03), max(1.07, max(ratios) + 0.03))  # rounding can exceed 1
        a.set_title(title)
        a.grid(color='#e5e5e5', lw=0.8)
        a.legend(fontsize=8, loc='upper center', bbox_to_anchor=(0.5, -0.13), frameon=False)
    a = ax[2]
    for kind, kname, col in (('v', '직진·후진', C_A), ('w', '회전', C_B)):
        rk = [r for r in rows if r['kind'] == kind and big(r) and np.isfinite(r['k']) and r['k'] != 0]
        if not rk:
            continue
        for r in rk:
            a.plot(r['tm'], r['spd'] / r['k'], '.', color=col, ms=3, alpha=0.35, zorder=2)
        tau, td = float(np.median([r['tau'] for r in rk])), float(np.median([r['td'] for r in rk]))
        t63 = float(np.median([r['tau'] + r['td'] for r in rk]))
        tt = np.linspace(0, 0.5, 400)
        a.plot(tt, fopdt(tt, 1.0, tau, td), '-', color=col, lw=2, zorder=3,
               label=f'{kname} {len(rk)}단계 중앙값: 지연 {td * 1000:.0f} ms + 시정수 {tau * 1000:.0f} ms '
                     f'(63 % 도달 {t63 * 1000:.0f} ms)')
    a.axhline(1.0, color=REF, lw=1, zorder=1)
    a.axhline(0.632, color=REF, lw=1, ls=':', zorder=1)
    a.text(0.49, 0.645, '63 %', color=INK2, fontsize=8, ha='right')
    a.text(0.49, 0.05, f'odom 주기 {odom_period * 1000:.0f} ms라서\n지연과 시정수의 나눔은 대략적',
           color=INK2, fontsize=8, ha='right', va='bottom')
    a.set_xlim(-0.05, 0.5)
    a.set_ylim(-0.1, 1.25)
    a.set_xlabel('명령을 바꾼 뒤 시간 [s]')
    a.set_ylabel('속도 / 정상 상태 속도')
    a.set_title('단계 응답 (0.05 m/s, 0.2 rad/s 이상)')
    a.grid(color='#e5e5e5', lw=0.8)
    a.legend(fontsize=8, loc='upper left', frameon=False)
    fig.suptitle(f'바퀴를 띄운 속도 측정: {name}', fontsize=11)
    fig.tight_layout()
    fig.savefig(out_png, dpi=120, facecolor='white', bbox_inches='tight')
    print(f'plot -> {out_png}')


if __name__ == '__main__':
    main()
