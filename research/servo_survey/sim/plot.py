"""Plot before/after paths. Usage: python3 sim/plot.py BEFORE_DIR AFTER_DIR OUT.png
Make the trace dirs with:  sim_wall --seeds 1 --trace DIR   (see sim/run_tests.sh)"""
import sys, csv, os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

before, after, out = sys.argv[1:4]
names = ["25x20_notch_in_left_wall", "120_deg_right_turn", "left_wall_gone_40_cm", "left_wall_gone_100_cm"]
titles = ["25x20 cm notch in left wall", "120 deg right turn", "left wall gone 40 cm", "left wall gone 100 cm (room)"]
colors = {0: "#1f77b4", 1: "#d62728", 2: "#d62728", 3: "#ff7f0e", 4: "#2ca02c", 5: "#9467bd"}
fig, axes = plt.subplots(2, len(names), figsize=(15, 7))
for r, (d, label) in enumerate([(before, "BEFORE (original sketch)"), (after, "AFTER (V_1 fixes)")]):
    for c, n in enumerate(names):
        ax = axes[r][c]
        for row in csv.reader(open(os.path.join(d, n + ".walls.csv"))):
            x1, y1, x2, y2 = map(float, row)
            ax.plot([x1, x2], [y1, y2], "k-", lw=2)
        rows = list(csv.DictReader(open(os.path.join(d, n + ".csv"))))
        xs = [float(q["x"]) for q in rows]; ys = [float(q["y"]) for q in rows]
        for i in range(len(rows) - 1):
            ax.plot(xs[i:i + 2], ys[i:i + 2], color=colors[int(rows[i]["state"])], lw=2)
        ax.plot(xs[-1], ys[-1], "ko", ms=5)
        ax.set_aspect("equal"); ax.grid(alpha=.2)
        ax.set_title(f"{titles[c]}\n{label}", fontsize=9)
from matplotlib.lines import Line2D
fig.legend(handles=[Line2D([0], [0], color=colors[k], lw=3, label=v) for k, v in
           {0: "FOLLOW", 1: "TURN", 3: "SEARCH", 5: "BACKUP"}.items()], loc="lower center", ncol=4)
fig.tight_layout(rect=(0, 0.04, 1, 1))
fig.savefig(out, dpi=110)
