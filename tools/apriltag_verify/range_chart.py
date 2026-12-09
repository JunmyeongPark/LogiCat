"""Read-range chart for the report: per arm pose x (native | 2x cubic), each frame as read / not read / tag not usable in view.
Distances: PnP range of the frame where read; for missed frames the distance of the same stop in the other pose,
or step-extrapolated (see report 4.1)."""
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager as fm
fm.fontManager.addfont('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'); plt.rcParams['font.family'] = fm.FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc').get_name()

# (distance m, status) status: 1 read, 0 tag in view but not read, -1 not usable (out of frame / gripper / mask)
up_n = [(2.27,0),(2.27,0),(2.03,0),(1.84,0),(1.65,1),(1.61,0),(1.44,1),(1.27,1),(1.10,1),(1.09,1),(1.07,1),(1.00,1),(0.93,1),(0.90,1),(0.82,1),(0.72,-1)]
up_x = [(2.27,0),(2.27,1),(2.03,1),(1.84,0),(1.65,1),(1.61,1),(1.43,1),(1.24,1),(1.09,1),(1.08,1),(1.06,1),(0.98,1),(0.93,1),(0.89,1),(0.80,1),(0.72,-1)]
lk_n = [(2.27,-1),(2.03,-1),(1.84,-1),(1.65,-1),(1.61,-1),(1.44,-1),(1.27,-1),(1.22,-1),(1.07,-1),(1.03,-1),(0.91,1),(0.85,1),(0.68,1),(0.49,1),(0.36,1)]
lk_x = [(2.27,-1),(2.03,-1),(1.84,-1),(1.65,-1),(1.61,-1),(1.44,-1),(1.27,-1),(1.22,-1),(1.07,-1),(1.03,-1),(0.89,1),(0.85,1),(0.68,1)]
rows = [('bin_look_pose · 원본', lk_n), ('bin_look_pose · 2배 확대', lk_x), ('손목 올림 · 원본', up_n), ('손목 올림 · 2배 확대', up_x)]
ranges = [(0.36, 0.91), (0.68, 0.89), (0.82, 1.65), (0.80, 2.27)]  # min..max distance actually read

fig, ax = plt.subplots(figsize=(9.5, 3.8), dpi=150)
for y, ((name, pts), (lo, hi)) in enumerate(zip(rows, ranges)):
    ax.barh(y, hi - lo, left=lo, height=0.5, color='#cfe3f7', zorder=1)
    for d, s in pts:
        if s == 1: ax.plot(d, y, 'o', ms=8, color='#1f6fbf', mec='white', mew=1.5, zorder=3)
        elif s == 0: ax.plot(d, y, 'x', ms=9, mew=2.2, color='#c0392b', zorder=3)
        else: ax.plot(d, y, '^', ms=7, color='#9a9a9a', zorder=2)
    ax.text(2.4, y, f'{lo:.2f}–{hi:.2f} m', va='center', fontsize=10, color='#222')
ax.set_yticks(range(len(rows)), [r[0] for r in rows])
ax.set_xlim(0.25, 2.75); ax.set_xticks([0.5, 1.0, 1.5, 2.0]); ax.set_xlabel('카메라 → 태그 거리 (m)')
ax.axvline(1.99, color='#777', ls='--', lw=1); ax.text(1.99, 3.55, '출발점→가장 먼 태그 1.99 m', fontsize=8, color='#555', ha='center', va='top', bbox=dict(fc='white', ec='none', pad=1))
ax.grid(axis='x', color='#e5e5e5', lw=0.8, zorder=0); ax.set_axisbelow(True)
for s in ('top', 'right'): ax.spines[s].set_visible(False)
from matplotlib.lines import Line2D
ax.legend(handles=[Line2D([], [], marker='o', ls='', color='#1f6fbf', ms=8, label='읽힘'),
                   Line2D([], [], marker='x', ls='', color='#c0392b', ms=9, mew=2.2, label='보이는데 못 읽음'),
                   Line2D([], [], marker='^', ls='', color='#9a9a9a', ms=7, label='화면 밖·집게에 가림'),
                   plt.Rectangle((0, 0), 1, 1, color='#cfe3f7', label='읽힌 거리 범위')],
          loc='lower center', bbox_to_anchor=(0.45, -0.42), ncol=4, frameon=False, fontsize=9)
ax.set_ylim(3.7, -0.5); ax.set_title('AprilTag(48 mm) 인식 거리: 팔 자세 × 영상 확대 (오른쪽 절반 마스크, id 32)', fontsize=11, loc='left')
fig.tight_layout(); fig.savefig('range.png')
