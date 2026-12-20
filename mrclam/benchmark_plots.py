"""Figures derived solely from aggregated batch metrics."""

import numpy as np
from matplotlib.colors import LinearSegmentedColormap, LogNorm
from matplotlib.figure import Figure
from matplotlib.patches import Rectangle
from matplotlib.ticker import MaxNLocator

from .replay import METHODS
from .plot import STYLES

INK = "#182f46"
MUTED = "#49637a"
META = {"Software": "MR.CLAM localization benchmark"}


def plot_accuracy(path, summary):
    groups = sorted({r["dataset"] for r in summary if r["dataset"] != "all"})
    index = {(r["dataset"], r["method"]): r for r in summary}
    labels = [f"Dataset {d}" for d in groups] + ["Mean", "Median"]
    values = np.array([[index[d, m][key] for m in METHODS] for d, key in
                       ([(d, "mean_rmse_m") for d in groups] +
                        [("all", "mean_rmse_m"), ("all", "median_rmse_m")])])
    height = 3.2 + .52 * len(labels)
    fig = Figure(figsize=(11.8, height), facecolor="white")
    fig.text(.052, 1 - .53/height, "Position error by recording", fontsize=21,
             weight="bold", color=INK)
    fig.text(.052, 1 - .89/height, "Mean trajectory RMSE in metres   /   Lower is better"
             "   /   Outlines mark the lowest unrounded value per row", fontsize=11, color=MUTED)
    ax = fig.add_axes([.162, 1.06/height, .79, 1 - 2.75/height])
    palette = LinearSegmentedColormap.from_list("errors",
              ["#eef7f6", "#b1e0dc", "#61b8b8", "#286e85", "#153250"])
    lo = max(.0001, float(values.min()))
    scale = LogNorm(vmin=lo, vmax=max(lo * 1.1, float(values.max())), clip=True)
    ax.imshow(np.maximum(values, lo), cmap=palette, norm=scale, aspect="auto")
    ax.set_xticks(range(len(METHODS)), [STYLES[m][0] for m in METHODS])
    ax.set_yticks(range(len(labels)), labels)
    ax.xaxis.tick_top()
    ax.tick_params(length=0, colors=INK, pad=10, labelsize=11)
    for label in [*ax.get_xticklabels(), *ax.get_yticklabels()[-2:]]:
        label.set_weight("bold")
    ax.spines[:].set_visible(False)
    for i in range(len(labels) - 1):
        ax.axhline(i + .5, lw=6 if i == len(groups)-1 else 2, color="white")
    for j in range(len(METHODS)-1):
        ax.axvline(j + .5, lw=2, color="white")
    for i, row in enumerate(values):
        for j, value in enumerate(row):
            best = value == row.min()
            color = "white" if scale(max(lo, value)) > .59 else INK
            ax.text(j, i, f"{value:.3f}", ha="center", va="center", color=color,
                    weight="bold" if best else "normal", fontsize=12)
            if best:
                ax.add_patch(Rectangle((j - .471, i - .402), .942, .804, fill=False,
                                       edgecolor=color, lw=1.6))
    count = index["all", METHODS[0]]["tracks"]
    fig.text(.052, .51/height, f"Bottom rows summarize all {count} trajectories with equal weight."
             "   Darker shading indicates higher error on a log scale.", color=MUTED, size=10)
    fig.savefig(path, dpi=150, metadata=META)


def plot_costs(path, paired):
    metrics = [("ms_per_1k", "Elapsed time", "ms per 1,000 odometry steps"),
               ("cpu_ms_per_1k", "Process CPU time", "ms per 1,000 odometry steps"),
               ("peak_mib", "Sampled peak RSS", "MiB per process"),
               ("extra_mib", "Increase over loaded baseline", "MiB per process")]
    fig = Figure(figsize=(13, 9), facecolor="white")
    axes = fig.subplots(2, 2)
    fig.subplots_adjust(left=.126, right=.96, top=.794, bottom=.093, wspace=.38, hspace=.53)
    fig.text(.045, .93, "Runtime and resident memory", fontsize=21, color=INK, weight="bold")
    fig.text(.045, .88, "Each dot is one trajectory after taking the median across passes."
             "   Thick lines span the middle 50%.   Diamonds show medians.", size=11, color=MUTED)
    for ax, (key, title, unit) in zip(axes.flat, metrics):
        ax.set_title(title, loc="left", color=INK, weight="bold", size=13, pad=12)
        ax.set_xlabel(unit, size=10, labelpad=7, color=MUTED)
        ax.spines[:].set_visible(False)
        ax.set_facecolor("#f5f8fa")
        ax.set_axisbelow(True)
        ax.grid(axis="x", color="#dee7ed", lw=.7)
        ax.set_yticks(range(len(METHODS)), [STYLES[m][0] for m in METHODS])
        ax.tick_params(length=0, pad=7, labelcolor=MUTED, labelsize=10)
        ax.xaxis.set_major_locator(MaxNLocator(6))
        ax.set_ylim(len(METHODS) - .5, -.5)
        right = max(1., max(r[key] for r in paired)) * 1.23
        ax.set_xlim(0, right)
        for i, method in enumerate(METHODS):
            vals = np.array([r[key] for r in paired if r["method"] == method])
            q1, med, q3 = np.percentile(vals, [25, 50, 75])
            color = STYLES[method][1]
            jitter = np.random.default_rng(i).uniform(-.22, .22, len(vals))
            ax.scatter(vals, i + jitter, s=13, linewidths=0, color=color, alpha=.36)
            ax.plot([q1, q3], [i, i], lw=5, color=color, solid_capstyle="round")
            ax.plot(med, i, marker="D", ms=6.5, color=INK, markeredgecolor="white")
            ax.text(.98 * right, i, f"{med:.2f}", ha="right", va="center",
                    color=INK, fontsize=10, weight="bold")
    fig.savefig(path, dpi=150, metadata=META)
