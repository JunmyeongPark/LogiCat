"""Success-rate table from robot_run.py results (CSV).

    python3 learning/smolvla/experiment_summary.py [~/vla_dataset/experiments/results.csv]
"""
import csv
import sys
from collections import defaultdict
from pathlib import Path

path = Path(sys.argv[1] if len(sys.argv) > 1 else Path.home() / "vla_dataset/experiments/results.csv").expanduser()
rows = [r for r in csv.DictReader(open(path)) if r["dry_run"] == "0"]
models = sorted({r["model"] for r in rows})
scen = sorted({r["scenario"] for r in rows})
tab = defaultdict(lambda: [0, 0])
for r in rows:
    for key in ((r["model"], r["scenario"]), (r["model"], "합계")):
        tab[key][0] += int(r["success"])
        tab[key][1] += 1
print("| 시나리오 | " + " | ".join(models) + " |")
print("|---|" + "---|" * len(models))
for s in scen + ["합계"]:
    cells = []
    for m in models:
        ok, n = tab[(m, s)]
        cells.append(f"{ok}/{n} ({100 * ok / n:.0f}%)" if n else "-")
    print(f"| {s} | " + " | ".join(cells) + " |")
