"""Headless summary of position error over time."""

import numpy as np
from matplotlib.figure import Figure
from matplotlib.ticker import MaxNLocator

STYLES = {
    "odometry": ("Odometry", "#586c83"),
    "ekf": ("EKF", "#2854a7"),
    "gated_99": ("99% gate", "#007a6a"),
    "is_ekf": ("IS-EKF", "#b54b1c"),
}


def plot_errors(robot, times, errors, rows, path):
    fig = Figure(figsize=(11, 6.3), facecolor="white")
    axes = fig.subplots(4, 1, sharex=True)
    fig.subplots_adjust(left=0.195, right=0.965, top=0.81, bottom=0.12, hspace=0.21)
    ink = "#182f46"
    fig.text(.04, .91, f"Robot {robot}   /   Position error", color=ink, size=20, weight="bold")
    fig.text(.04, .856, "Each curve shows 1-second RMSE. All four panels use the same scale.",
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
