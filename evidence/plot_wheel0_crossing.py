import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({"font.family": ["Microsoft YaHei", "Noto Sans CJK SC", "DejaVu Sans"], "axes.unicode_minus": True})
fig, axes = plt.subplots(2, 2, figsize=(11, 6), sharex="col", sharey="row", layout="constrained")
for col, (path, title, reference) in enumerate(zip(sys.argv[1:3], ("限幅前 · live_center02", "限幅后 · antirev_center01"), ("3105", "3066"))):
    with Path(path).open(encoding="utf-8", newline="") as stream:
        rows = [(float(r["elapsed_us"]) / 1000, float(r["rpm"]), float(r["out2"])) for r in csv.DictReader(stream)]
    crossing = next(r for r in rows if r[0] >= 0 and r[1] == -5)
    window = [r for r in rows if -12 <= r[0] - crossing[0] <= 40]
    minimum = min(window, key=lambda r: r[1])
    print(title, crossing, minimum)
    times = [r[0] - crossing[0] for r in window]
    for ax in axes[:, col]:
        ax.axvline(0, color="0.45", linestyle="--", linewidth=1)
        ax.axhline(0, color="0.55", linewidth=0.8)
        ax.grid(alpha=0.18)
    speed, current = axes[:, col]
    speed.plot(times, [r[1] for r in window], ".-", color="#005083", markersize=2)
    speed.scatter(minimum[0] - crossing[0], minimum[1], color="#005083", zorder=4)
    speed.annotate(f"{minimum[1]:g} rpm", (minimum[0] - crossing[0], minimum[1]), xytext=(0, 14), textcoords="offset points", ha="center")
    speed.set_title(f"{title}  |  退档前约 {reference} rpm")
    current.step(times, [r[2] for r in window], where="post", color="#9d3924")
    current.scatter(0, crossing[2], color="#9d3924", zorder=4)
    current.annotate(f"{crossing[2]:g}", (0, crossing[2]), xytext=(8, -18 if crossing[2] else 12), textcoords="offset points")
    current.set_xlabel("距本轮首个 −5 rpm 样本的时间 (ms)")
axes[0, 0].set_ylabel("轮 0 转速反馈 (rpm)")
axes[1, 0].set_ylabel("轮 0 电流指令 (原始值)")
fig.suptitle("架空、摇杆居中 · 小陀螺 2 → 云台跟随 3 · 过零局部")
fig.savefig(sys.argv[3], dpi=170)
