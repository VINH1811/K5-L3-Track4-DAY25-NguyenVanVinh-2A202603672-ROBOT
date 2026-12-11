"""Vẽ biểu đồ từ results/*.csv (bonus trình bày). Chạy từ src/robot/: python figures/plot.py

Cần matplotlib (không có trong requirements.txt của lab): python -m pip install matplotlib
"""
import csv
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
RES = HERE.parent / "results"


def read(name):
    with open(RES / f"{name}.csv", newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def phase_grid(rows, source):
    widths = sorted({float(r["width"]) for r in rows})
    lds = sorted({float(r["lookahead"]) for r in rows})
    grid = np.zeros((len(widths), len(lds)))
    for r in rows:
        if r["split"] == "tuning" and r["path_source"] == source:
            grid[widths.index(float(r["width"])), lds.index(float(r["lookahead"]))] += int(r["success"])
    return widths, lds, grid


def plot_phase():
    rows = read("phase")
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2), sharey=True)
    for ax, source, title in zip(axes, ("centerline", "astar"), ("Bám tâm hành lang", "Bám đường A*")):
        widths, lds, grid = phase_grid(rows, source)
        im = ax.imshow(grid, origin="lower", cmap="RdYlGn", vmin=0, vmax=5, aspect="auto")
        for i in range(len(widths)):
            for j in range(len(lds)):
                ax.text(j, i, f"{int(grid[i, j])}", ha="center", va="center", fontsize=9)
        ax.plot(np.arange(len(lds)), [(ld + 0.2 - widths[0]) / (widths[1] - widths[0]) for ld in lds],
                "k--", lw=1, label="l_d = W − 0,2 m")
        ax.set_xticks(range(len(lds)), [f"{v:.1f}" for v in lds])
        ax.set_yticks(range(len(widths)), [f"{v:.1f}" for v in widths])
        ax.set_ylim(-0.5, len(widths) - 0.5)
        ax.set_xlabel("Khoảng nhìn trước l_d (m)")
        ax.set_title(f"{title}\nsố lượt tới đích / 5 (tuning)", fontsize=10)
    axes[0].set_ylabel("Bề rộng hành lang W (m)")
    axes[0].legend(loc="lower right", fontsize=8)
    fig.colorbar(im, ax=axes, label="Số lượt tới đích trên 5 seed tuning", shrink=0.9)
    fig.suptitle("TN B · v_ref = 0,6 m/s", fontsize=11, y=1.04)
    fig.savefig(HERE / "phase_heatmap.png", dpi=110, bbox_inches="tight")
    plt.close(fig)


def plot_matrix():
    rows = [r for r in read("matrix") if r["split"] == "tuning"]
    planners = ["astar", "astar_smooth", "rrtstar", "rrtstar_smooth"]
    labels = ["A*", "A* + làm mượt", "RRT*", "RRT* + làm mượt"]
    lds = [0.3, 0.6, 1.0]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    width = 0.25
    for k, ld in enumerate(lds):
        succ = [sum(int(r["success"]) for r in rows if r["planner"] == p and float(r["lookahead"]) == ld)
                for p in planners]
        clear = [min(float(r["min_clearance"]) for r in rows if r["planner"] == p and float(r["lookahead"]) == ld)
                 for p in planners]
        x = np.arange(len(planners)) + (k - 1) * width
        axes[0].bar(x, succ, width, label=f"l_d = {ld} m")
        axes[1].bar(x, np.array(clear) * 100, width, label=f"l_d = {ld} m")
    for ax in axes:
        ax.set_xticks(range(len(planners)), labels)
        ax.legend(fontsize=8)
    axes[0].set_ylabel("Số lượt tới đích / 5")
    axes[0].set_ylim(0, 6.2)
    axes[0].set_title("TN A · tới đích theo planner × l_d (tuning)")
    axes[1].axhline(0, color="k", lw=0.8)
    axes[1].set_ylabel("Khoảng hở nhỏ nhất (cm, âm = va chạm)")
    axes[1].set_title("TN A · khoảng hở nhỏ nhất trên 5 phòng (tuning)")
    fig.suptitle("v_ref = 0,6 m/s, làm phồng 0,25 m", fontsize=11)
    fig.savefig(HERE / "matrix_bars.png", dpi=110, bbox_inches="tight")
    plt.close(fig)


if __name__ == "__main__":
    plot_phase()
    plot_matrix()
    print("Đã ghi figures/phase_heatmap.png và figures/matrix_bars.png")
