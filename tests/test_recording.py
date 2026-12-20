import csv
import tempfile
import unittest
from pathlib import Path
from zipfile import ZipFile

import numpy as np

from mrclam.__main__ import run
from mrclam.data import load
from mrclam.replay import METHODS, replay, replay_path

# Synthetic straight line at 1 m/s with one landmark at x = 3 m.
FILES = {
    "Barcodes.dat": "2 13\n6 42\n",
    "Landmark_Groundtruth.dat": "6 3 0 0 0\n",
    "Robot1_Groundtruth.dat": "10 0 0 0\n10.5 .5 0 0\n11.5 1.5 0 0\n",
    "Robot1_Odometry.dat": "10.5 1 0\n10 1 0\n11 1 0\n11.5 1 0\n",
    "Robot1_Measurement.dat": "11.5 42 1.5 0\n10.5 13 7 1\n10.25 42 2.75 0\n",
}


class RecordingTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        folder = self.root / "recording"
        folder.mkdir()
        self.zip = self.root / "sample.zip"
        with ZipFile(self.zip, "w") as archive:
            for name, contents in FILES.items():
                (folder / name).write_text(contents, encoding="ascii")
                archive.writestr("recording/" + name, contents)

    def test_alignment_sorting_barcode_filter_and_gap(self):
        for path in (self.root, self.root / "recording", self.zip):
            with self.subTest(path=path):
                record = load(path)
                np.testing.assert_allclose(record.controls[:, 0], [0, .5, 1, 1.5])
                self.assertEqual([x[0] for x in record.observations], [.25, 1.5])
                self.assertTrue(np.isnan(record.truth_xy[2]).all())
                self.assertTrue(np.isfinite(record.truth_xy[3]).all())

    def test_straight_line_with_heading_uncertainty(self):
        recording = load(self.zip)
        for method in METHODS:
            _, row = replay(recording, method)
            if method == "pf":
                self.assertLess(row["rmse_m"], .02)
            elif method == "ukf":
                # Averaging rotated velocities shortens the mean displacement.
                self.assertGreater(row["rmse_m"], 0.)
                self.assertLess(row["rmse_m"], .002)
            else:
                self.assertAlmostEqual(row["rmse_m"], 0.)
            self.assertEqual(row["samples"], 3)
            self.assertEqual(row["updates"], 0 if method == "odometry" else 2)

    def test_truth_only_affects_scores_after_initialization(self):
        recording = load(self.root)
        for method in ("ukf", "pf"):
            path, errors, _ = replay_path(recording, method)
            self.assertTrue(np.isnan(errors[2]))
            recording.truth_xy[1:] += 10
            again, changed, _ = replay_path(recording, method)
            np.testing.assert_array_equal(again, path)
            self.assertGreater(changed[-1], 10)
            recording.truth_xy[1:] -= 10

    def test_output_files(self):
        output = self.root / "out"
        run(self.zip, [1], output, seeds=(42, 45))
        with (output / "pf_runs.csv").open(encoding="utf-8") as stream:
            runs = list(csv.DictReader(stream))
            self.assertEqual([r["seed"] for r in runs], ["42", "45"])
            self.assertNotEqual(runs[0]["rmse_m"], runs[1]["rmse_m"])
        with (output / "metrics.csv").open(encoding="utf-8") as stream:
            rows = list(csv.DictReader(stream))
            self.assertEqual([row["method"] for row in rows], list(METHODS))
            self.assertEqual(rows[-1]["rmse_m"], runs[0]["rmse_m"])
        for name in ("errors.png", "trajectories.png", "particles.png"):
            self.assertEqual((output / name).read_bytes()[:8], b"\x89PNG\r\n\x1a\n")
        full = self.root / "full"
        run(self.zip, [1], full, trajectory_seconds=0)
        run(self.zip, [1], output, trajectory_seconds=.5)
        self.assertEqual((output / "metrics.csv").read_bytes(), (full / "metrics.csv").read_bytes())
        self.assertNotEqual((output / "trajectories.png").read_bytes(),
                            (full / "trajectories.png").read_bytes())
