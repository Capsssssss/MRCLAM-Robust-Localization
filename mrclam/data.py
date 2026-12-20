"""Read a single recording without extracting or modifying the source."""

from dataclasses import dataclass
from pathlib import Path, PurePosixPath
from zipfile import ZipFile

import numpy as np


@dataclass
class Recording:
    controls: np.ndarray
    observations: list[tuple[float, np.ndarray, np.ndarray]]
    truth_xy: np.ndarray
    initial_pose: np.ndarray


def _read_tables(source, robot):
    names = [f"Robot{robot}_{kind}.dat" for kind in ("Groundtruth", "Odometry", "Measurement")]
    names.extend(["Barcodes.dat", "Landmark_Groundtruth.dat"])
    if source.is_dir():
        folders = [source] if (source / names[0]).is_file() else [
            p.parent for p in source.glob(f"*/{names[0]}")
        ]
        if len(folders) != 1:
            raise ValueError(f"Expected one recording under {source} containing {names[0]}")
        return [np.loadtxt(folders[0] / name, ndmin=2) for name in names]

    with ZipFile(source) as archive:
        matches = [PurePosixPath(p).parent for p in archive.namelist()
                   if PurePosixPath(p).name == names[0] and "__MACOSX" not in p]
        if len(matches) != 1:
            raise ValueError(f"Expected one recording in the ZIP containing {names[0]}")
        tables = []
        for name in names:
            with archive.open(str(matches[0] / name)) as stream:
                tables.append(np.loadtxt(stream, ndmin=2))
        return tables


def load(source, robot=1):
    """Align to odometry time. Ignore observations of moving robots."""
    truth, odometry, measurements, codes, points = _read_tables(Path(source), robot)
    for table, cols in zip((truth, odometry, measurements, codes, points), (4, 3, 4, 2, 3)):
        if table.shape[1] < cols or not np.isfinite(table[:, :cols]).all():
            raise ValueError("Invalid or missing MR.CLAM data columns")
    if len(truth) < 2 or np.any(np.diff(truth[:, 0]) < 0):
        raise ValueError("Expected time-ordered ground truth")
    # Some recordings open with a reversed pair. Never propagate backwards.
    if np.any(np.diff(odometry[:, 0]) < 0):
        odometry = odometry[np.argsort(odometry[:, 0], kind="stable")]

    keep = (odometry[:, 0] >= truth[0, 0]) & (odometry[:, 0] <= truth[-1, 0])
    controls = odometry[keep, :3]
    if len(controls) < 2:
        raise ValueError("Insufficient overlap between odometry and ground truth")
    times = controls[:, 0].copy()
    controls[:, 0] -= times[0]
    landmarks = {int(row[0]): row[1:3] for row in points}
    by_code = {int(code): landmarks[int(subject)] for subject, code in codes[:, :2]
               if int(subject) in landmarks}
    observations = [
        (t - times[0], by_code[int(code)], np.array([distance, bearing]))
        for t, code, distance, bearing in measurements[:, :4]
        if times[0] <= t <= times[-1] and int(code) in by_code
    ]
    observations.sort(key=lambda item: item[0])
    if not observations:
        raise ValueError("No landmark observations overlap this recording")

    xy = np.column_stack([np.interp(times, truth[:, 0], truth[:, i]) for i in (1, 2)])
    heading = np.interp(times[0], truth[:, 0], np.unwrap(truth[:, 3]))
    initial = np.r_[xy[0], heading]
    # Avoid scoring across long gaps in the tracking system.
    right = np.clip(np.searchsorted(truth[:, 0], times), 1, len(truth) - 1)
    left_t, right_t = truth[right - 1, 0], truth[right, 0]
    xy[(right_t - left_t > 0.5) & (times != left_t) & (times != right_t)] = np.nan
    if not np.isfinite(xy).all(axis=1).any():
        raise ValueError("No supported ground-truth samples")
    return Recording(controls, observations, xy, initial)
