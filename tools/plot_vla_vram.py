"""Draw estimated VRAM of VLA candidates against the 8GB laptop limit (docs/smolvla-selection.md)."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

for name in ('NanumSquare', 'Noto Sans CJK KR', 'Noto Sans CJK TC'):
    if any(f.name == name for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family'] = name
        break

# (label, inference GB, training GB with the lightest practical method). Estimates, not measured.
MODELS = [
    ('VLA-Adapter (0.5B)', 1.5, 5.5),
    ('SmolVLA (0.45B)', 2.0, 6.0),
    ('SmolVLA + 분기 언어 경로', 2.5, 6.0),
    ('SmolVLA + SmolVLM2-500M', 3.0, 6.0),
    ('X-VLA / Evo-1 (~0.9B)', 2.5, 7.0),
    ('MiniVLA (1B)', 3.0, 7.0),
    ('NORA (3B, 4bit/QLoRA)', 4.0, 10.0),
    ('GR00T N1.5 (3B)', 7.0, 16.0),
    ('pi0 (3.3B)', 7.5, 22.0),
    ('OpenVLA (7B)', 7.0, 27.0),
]


def main(out='docs/figures/vla-vram-8gb.png'):
    labels = [m[0] for m in MODELS][::-1]
    inf = [m[1] for m in MODELS][::-1]
    tr = [m[2] for m in MODELS][::-1]
    y = range(len(labels))
    fig, ax = plt.subplots(figsize=(9, 5.5), dpi=150)
    ax.barh([i + .2 for i in y], inf, height=.38, color='#2a78d6', label='추론 VRAM')
    ax.barh([i - .2 for i in y], tr, height=.38, color='#eb6834', alpha=.75, hatch='//', label='학습 VRAM (가장 가벼운 방식)')
    ax.axvline(8, color='#d03b3b', ls='--', lw=2, label='RTX 5060 Laptop 8GB')
    ax.set_yticks(list(y), labels)
    ax.set_xlabel('VRAM (GB, 공개 자료 기반 추정)')
    ax.set_xlim(0, 28)
    ax.grid(axis='x', color='#e1e0d9')
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    ax.legend(loc='upper right', frameon=False)
    fig.tight_layout()
    fig.savefig(out)


# Success rates (%) reported in the SmolVLA paper (arXiv:2506.01844). Meta-World pi0 uses the lower bound.
BENCH = {'LIBERO 평균': {'SmolVLA (0.45B)': 87.3, 'pi0 (3.3B)': 86.0, 'OpenVLA (7B)': 76.5},
         'Meta-World 평균': {'SmolVLA (0.45B)': 57.3, 'pi0 (3.3B)': 47.9},
         'SO-100 실물': {'SmolVLA (0.45B)': 78.3, 'pi0 (3.3B)': 61.7, 'ACT (0.08B)': 48.3}}
COLORS = {'SmolVLA (0.45B)': '#2a78d6', 'pi0 (3.3B)': '#eb6834', 'OpenVLA (7B)': '#1baf7a', 'ACT (0.08B)': '#898781'}


def bench(out='docs/figures/vla-benchmarks.png'):
    fig, ax = plt.subplots(figsize=(9, 4.2), dpi=150)
    names = list(COLORS)
    w = .2
    for gi, (group, vals) in enumerate(BENCH.items()):
        present = [n for n in names if n in vals]
        for k, n in enumerate(present):
            x = gi + (k - (len(present) - 1) / 2) * w
            ax.bar(x, vals[n], w * .9, color=COLORS[n])
            ax.text(x, vals[n] + 1, f'{vals[n]:.1f}', ha='center', fontsize=8)
    ax.set_xticks(range(len(BENCH)), list(BENCH))
    ax.set_ylabel('성공률 (%)')
    ax.set_ylim(0, 100)
    ax.grid(axis='y', color='#e1e0d9')
    ax.set_axisbelow(True)
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    ax.legend(handles=[plt.Rectangle((0, 0), 1, 1, color=c) for c in COLORS.values()], labels=names,
              loc='upper right', frameon=False, ncol=4, fontsize=8)
    fig.tight_layout()
    fig.savefig(out)


if __name__ == '__main__':
    import os
    os.makedirs('docs/figures', exist_ok=True)
    main()
    bench()
