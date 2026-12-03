"""Plot gripper command vs measured jaw width (this folder's report.md). python3 plot_width.py"""
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

cmd = np.array([0.019, 0.012, 0.005, -0.002, -0.010, 0.012, 0.009, 0.015, 0.017, 0.019])  # m; repeats kept
width = np.array([73, 65.5, 47, 30, 16, 65, 58, 74.8, 72, 72])  # mm, calipers, inner faces at the fingertips
PAD = 6.5                                              # mm, fitted finger-pad offset


def urdf(q):
    return 2000 * q + 42 - PAD  # finger origins at +-(0.021 + q) m


plt.rcParams.update({"font.family": "Noto Sans CJK JP", "axes.spines.top": False, "axes.spines.right": False,
                     "axes.edgecolor": "#9c9c9c", "axes.labelcolor": "#333333", "xtick.color": "#555555",
                     "ytick.color": "#555555"})
fig, ax = plt.subplots(figsize=(7, 4.6), dpi=150)
q = np.linspace(-0.010, 0.019, 50)
ax.plot(q * 1000, urdf(q), color="#f47230", lw=2, label=f"URDF 예상 (2 mm/mm, 패드 {PAD} mm 뺌)")
ax.plot(cmd * 1000, width, "o", ms=8, color="#257de0", mec="white", mew=2, label="캘리퍼스 실측", zorder=3)
ax.grid(True, color="#e6e6e6", lw=0.8)
ax.set_axisbelow(True)
ax.set_xlabel("그리퍼 명령값 (mm, −10 = 끝까지 닫힘, 19 = 끝까지 열림)")
ax.set_ylabel("두 손가락 안쪽 폭 (mm)")
ax.set_title("그리퍼 명령값 대비 실제 벌림 폭 (2026-12-03, 이 로봇)", fontsize=11, color="#333333", loc="left")
for c, w in [(c, w) for c, w in zip(cmd * 1000, width) if c in (-10, -2, 5, 9)] + [(12, 65.5)]:
    d = w - urdf(c / 1000)
    ax.annotate(f"{w:g} mm ({d:+.1f})" + (", 다시 재도 65 mm" if c == 12 else ""), (c, w), xytext=(-135, -4) if c == 12 else (-30, 8) if c == 15 else (-88, -4) if c == 9 else (8, -14 if c < 15 else 6), textcoords="offset points",
                fontsize=8.5, color="#333333")
ax.axvspan(15, 19, color="#e6e6e6", alpha=0.5, lw=0)
ax.text(17, 50, "0.015~0.019\n모터는 돌지만\n폭은 72~75 mm\n거의 그대로", fontsize=8, color="#555555", ha="center", va="top")
ax.annotate("", (15, 74.8), xytext=(0, 0), textcoords="offset points", fontsize=8.5,
            color="#333333", arrowprops=dict(arrowstyle="-", color="#9c9c9c", lw=0.8))
ax.axhline(16, color="#9c9c9c", lw=0.8, ls=":")
ax.text(0, 17.5, "최소 16 mm: 더 얇은 물체는 못 잡음", fontsize=8, color="#555555")
ax.set_ylim(10, 84)
ax.legend(frameon=False, fontsize=8.5, loc="upper left")
fig.tight_layout()
fig.savefig(Path(__file__).with_name("width.png"))
