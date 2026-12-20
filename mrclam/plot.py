"""Headless summary of position error over time."""

import numpy as np
from matplotlib.figure import Figure
from matplotlib.ticker import MaxNLocator

STYLES = {
    "odometry": ("Odometry", "#586c83"),
    "ekf": ("EKF", "#2854a7"),
    "gated_99": ("99% gate", "#007a6a"),
    "is_ekf": ("IS-EKF", "#b54b1c"),
    "ukf": ("UKF", "#7746b4"),
}


def plot_errors(robot, times, errors, rows, path):
    fig = Figure(figsize=(11, 7.6), facecolor="white")
    axes = fig.subplots(len(rows), 1, sharex=True)
    fig.subplots_adjust(left=0.195, right=0.965, top=0.81, bottom=0.12, hspace=0.21)
    ink = "#182f46"
    fig.text(.04, .91, f"Robot {robot}   /   Position error", color=ink, size=20, weight="bold")
    fig.text(.04, .856, "Each curve shows 1-second RMSE in metres. All panels use the same scale.",
             size=11, color="#516679")
    seconds = times.astype(int)
    extent = int(seconds[-1]) + 1
    bins = np.arange(extent) + 0.5
    levels = []
    for row in rows:
        error = errors[row["method"]]
        valid = np.isfinite(error)
        counts = np.bincount(seconds[valid], minlength=extent)
        sums = np.bincount(seconds[valid], weights=error[valid]**2, minlength=extent)
        levels.append(np.sqrt(sums / np.where(counts, counts, np.nan)))
    top = max(1., np.ceil(np.nanmax(levels) * 1.04))
    for ax, row, level in zip(axes, rows, levels):
        name, color = STYLES[row["method"]]
        ax.set_facecolor("#f6f8fa")
        ax.fill_between(bins, 0, level, color=color, alpha=0.14, linewidth=0)
        ax.plot(bins, level, color=color, lw=1.25)
        ax.set(xlim=(0, extent), ylim=(0, top))
        ax.yaxis.set_major_locator(MaxNLocator(3, integer=True))
        ax.grid(axis="y", color="#dce3e9", lw=0.65)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, labelcolor="#516679", pad=7, labelsize=9)
        ax.text(-.19, .62, name, color=color, size=12, weight="bold", transform=ax.transAxes)
        ax.text(-.19, .32, f"{row['rmse_m']:.3f} m RMSE", color=ink, size=10,
                transform=ax.transAxes)
    axes[-1].set_xlabel("Elapsed time (s)", labelpad=9, color=ink)
    fig.savefig(path, dpi=150, metadata={"Software": "MR.CLAM localization benchmark"})


def plot_trajectories(robot, times, truth, paths, seconds, path):
    """Use one coordinate frame for all paths, with gaps in unsupported truth."""
    end = min(times[-1], seconds) if seconds else times[-1]
    stop = np.searchsorted(times, end, side="right")
    reference = truth[:stop]
    tracks = [("Ground truth", "#253b50", reference)]
    tracks.extend((*STYLES[key], xy[:stop]) for key, xy in paths.items())
    points = np.vstack([xy for _, _, xy in tracks])
    low, high = np.nanmin(points, axis=0), np.nanmax(points, axis=0)
    cx, cy = (low + high) / 2
    width = max(high[0] - low[0], 1.35 * (high[1] - low[1]), 1.) * 1.13
    height = width / 1.35
    fig = Figure(figsize=(12, 7.5), facecolor="white")
    axes = fig.subplots(2, 3, sharex=True, sharey=True)
    fig.subplots_adjust(left=.072, right=.975, bottom=.10, top=.785, wspace=.09, hspace=.24)
    fig.text(.048, .918, f"Robot {robot}   /   XY trajectories", size=20,
             color="#182f46", weight="bold")
    fig.text(.048, .864, f"0–{end:g} s    ·    Dashed line shows ground truth    ·    "
             "Circle marks the start, square marks the end", size=11, color="#516679")
    for i, (ax, (label, color, xy)) in enumerate(zip(axes.flat, tracks)):
        ax.set(xlim=(cx - width / 2, cx + width / 2), ylim=(cy - height / 2, cy + height / 2),
               aspect="equal", facecolor="#f5f8fa")
        ax.set_axisbelow(True)
        ax.grid(color="#dbe3ea", lw=.6)
        ax.spines[:].set_visible(False)
        ax.set_title(label, loc="left", color=color, fontsize=12, weight="bold")
        ax.tick_params(length=0, labelcolor="#516679", pad=5, labelsize=9)
        ax.xaxis.set_major_locator(MaxNLocator(5))
        ax.yaxis.set_major_locator(MaxNLocator(5))
        ax.plot(*xy.T, color=color, lw=1.7)
        if i:
            ax.plot(*reference.T, color="#162d43", linestyle=(0, (3, 4)), lw=.95, alpha=.75)
        for point, marker in ((xy[0], "o"), (xy[-1], "s")):
            ax.plot(*point, marker=marker, markersize=7, color=color, markeredgecolor="white")
    fig.supxlabel("x (m)", y=.026, size=11, color="#182f46")
    fig.supylabel("y (m)", x=.015, size=11, color="#182f46")
    fig.savefig(path, dpi=150, metadata={"Software": "MR.CLAM localization benchmark"})
