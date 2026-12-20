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
    "pf": ("PF", "#b12361"),
}


def plot_errors(robot, times, errors, rows, path):
    fig = Figure(figsize=(11, 8.7), facecolor="white")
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
    tracks = [(*STYLES[key], xy[:stop]) for key, xy in paths.items()]
    points = np.vstack([reference, *(xy for _, _, xy in tracks)])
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
    for ax, (label, color, xy) in zip(axes.flat, tracks, strict=True):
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
        ax.plot(*reference.T, color="#162d43", linestyle=(0, (3, 4)), lw=.95, alpha=.75)
        for point, marker in ((xy[0], "o"), (xy[-1], "s")):
            ax.plot(*point, marker=marker, markersize=7, color=color, markeredgecolor="white")
    fig.supxlabel("x (m)", y=.026, size=11, color="#182f46")
    fig.supylabel("y (m)", x=.015, size=11, color="#182f46")
    fig.savefig(path, dpi=150, metadata={"Software": "MR.CLAM localization benchmark"})


def plot_particles(robot, diagnostics, path):
    """Illustrate one actual measurement and the pre-resampling ESS sequence."""
    n, seed = diagnostics["particles"], diagnostics["seed"]
    snap = diagnostics["snapshot"]
    ess = diagnostics["ess"][:100]
    ink, muted, accent = "#182f46", "#516679", STYLES["pf"][1]
    fig = Figure(figsize=(12, 7.3), facecolor="white")
    fig.text(.055, .918, f"Robot {robot}   /   Particle filter", size=20, weight="bold", color=ink)
    if snap is None:
        fig.text(.055, .8, "No valid landmark updates", color=muted)
    else:
        event = "First resampling" if snap.copies is not None else "First update"
        fig.text(.055, .857, f"{n} particles   ·   Seed {seed}   ·   {event} at {snap.stamp:.3f} s"
                 f"   ·   {diagnostics['resamples']:,} resampling events in the full run",
                 size=11, color=muted)
        grid = fig.add_gridspec(2, 3, left=.078, right=.961, bottom=.098, top=.768,
                                height_ratios=[1.85, 1], hspace=.51, wspace=.27)
        last = snap.copies if snap.copies is not None else snap.posterior
        third = "Copies per parent" if snap.copies is not None else "No resampling"
        panels = [("Prior weights", snap.prior, "#2854a7"),
                  ("Posterior weights", snap.posterior, accent), (third, last, "#007a6a")]
        # Display offsets so the three panels always have identical spatial limits.
        delta = snap.xy - snap.prior @ snap.xy
        half = max(.01, np.abs(delta).max() * 1.08)
        for j, (title, values, color) in enumerate(panels):
            ax = fig.add_subplot(grid[0, j])
            ax.set(aspect="equal", xlim=(-half, half), ylim=(-half, half),
                   xlabel="x offset (m)", facecolor="#f5f8fa")
            if j == 0:
                ax.set_ylabel("y offset (m)")
            ax.set_title(title, color=color, fontsize=12, weight="bold", pad=9)
            ax.scatter(*delta.T, s=4, color="#b5c5d2", alpha=.42, linewidths=0)
            ax.scatter(*delta.T, s=90 * values / values.max(), color=color, alpha=.55, linewidths=0)
            ax.spines[:].set_visible(False)
            ax.tick_params(length=0, labelcolor=muted, labelsize=9)
            ax.xaxis.set_major_locator(MaxNLocator(4))
            ax.yaxis.set_major_locator(MaxNLocator(4))
        ax = fig.add_subplot(grid[1, :])
        x = np.arange(1, len(ess) + 1)
        below = ess < n / 2
        ax.axhline(n / 2, color=muted, ls="--", lw=1, label="Threshold N / 2")
        ax.plot(x, ess, color="#2854a7", lw=1.25, marker=".", ms=4)
        ax.scatter(x[below], ess[below], s=18, color=accent, zorder=3, label="Resampled")
        ax.set(xlim=(.5, len(x) + .5), ylim=(-.04 * n, n * 1.04), ylabel="ESS",
               xlabel="Landmark update index", facecolor="#f5f8fa")
        ax.set_title("Effective sample size before resampling", loc="left",
                     color=ink, fontsize=12, weight="bold", pad=11)
        ax.legend(frameon=False, ncol=2, loc="lower right", bbox_to_anchor=(1., 1.01), fontsize=9)
        ax.spines[:].set_visible(False)
        ax.xaxis.set_major_locator(MaxNLocator(10, integer=True))
        ax.tick_params(length=0, labelcolor=muted, labelsize=9)
    fig.savefig(path, dpi=150, metadata={"Software": "MR.CLAM localization benchmark"})
