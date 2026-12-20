import csv
from pathlib import Path
import tempfile
import unittest
from zipfile import ZipFile

from test_recording import FILES

from mrclam.benchmark import locate, run
from mrclam.replay import METHODS
from mrclam.report import combine, from_archive, read_pass, render, summarize, validate


def tiny_pass(seed, wall):
    config = dict(datasets=[1], robots=[1, 2], methods=list(METHODS),
                  seed=seed, particles=512, workers=1)
    rows = [dict(dataset=1, robot=i, method=m, samples=i*10, steps=i*10, observations=5,
                 duration_s=5., clipped=0, updates=4, rmse_m=float(i), p95_m=2.,
                 seed=seed if m == "pf" else "", particles=512 if m == "pf" else "",
                 wall_s=wall, cpu_s=wall, ms_per_1k=wall*1e6/(i*10), peak_mib=40.,
                 baseline_mib=38., extra_mib=2., rss_reads=10)
            for i in (1, 2) for m in METHODS]
    return config, rows


class BenchmarkTests(unittest.TestCase):
    def test_equal_track_weight_and_median_runtime(self):
        passes = [tiny_pass(s, w) for s, w in [(1, 1.), (2, 50.), (3, 2.)]]
        passes[1][1][-1]["rmse_m"] = 5.
        cfg, raw, paired = combine(passes)
        self.assertEqual(cfg["seeds"], [1, 2, 3])
        self.assertEqual(len(raw), 36)
        self.assertEqual(len(paired), 12)
        summary = summarize(paired)
        self.assertEqual(summary[0]["mean_rmse_m"], 1.5)
        self.assertEqual(summary[0]["median_wall_s"], 2.)
        self.assertEqual(summary[5]["mean_rmse_m"], 2.)

    def test_missing_or_duplicate_case_is_an_error(self):
        cfg, rows = tiny_pass(42, 1.)
        for broken in (rows[:-1], rows + rows[:1], rows[:-1] + rows[:1]):
            with self.assertRaises(ValueError):
                validate(cfg, broken)

    def test_invalid_cost_or_coverage_is_an_error(self):
        for field, value in [("samples", 3), ("wall_s", 0.), ("extra_mib", -2.),
                             ("rmse_m", float("nan")), ("steps", 0), ("ms_per_1k", 4.)]:
            cfg, rows = tiny_pass(42, 1.)
            rows[0][field] = value
            with self.assertRaises(ValueError, msg=field):
                validate(cfg, rows)

    def test_different_settings_or_baseline_scores_are_rejected(self):
        for field in ("particles", "workers", "rmse_m"):
            first, second = tiny_pass(42, 1.), tiny_pass(43, 2.)
            if field == "rmse_m":
                second[1][0][field] = .7
            else:
                second[0][field] += 1
            with self.assertRaises(ValueError):
                combine([first, second])

    def test_directory_and_archive_layouts(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            nested = root / "MRCLAM_Dataset4" / "MRSLAM_Dataset4"
            nested.mkdir(parents=True)
            (nested / "Barcodes.dat").touch()
            self.assertEqual(locate(root, 4), nested.parent)
            z = root / "MRCLAM2.zip"
            z.touch()
            self.assertEqual(locate(root, 2), z)
            with self.assertRaises(FileNotFoundError):
                locate(root, 9)

    def test_published_benchmark_matches_reference(self):
        root = Path(__file__).resolve().parents[1] / "results"
        cfg, raw, paired = from_archive(root / "benchmark")
        self.assertEqual((len(raw), len(paired)), (810, 270))
        self.assertEqual(cfg["seeds"], [42, 43, 44])
        with (root / "metrics.csv").open(encoding="utf-8") as stream:
            reference = {(int(r["robot"]), r["method"]): r for r in csv.DictReader(stream)}
        for r in raw:
            if r["dataset"] == 1 and r["trial"] == 1:
                old = reference.pop((r["robot"], r["method"]))
                self.assertEqual(r["samples"], int(old["samples"]))
                for field in ("rmse_m", "p95_m"):
                    self.assertAlmostEqual(r[field], float(old[field]))
        self.assertFalse(reference)
        with (root / "benchmark" / "summary.csv").open(encoding="utf-8") as stream:
            stored = list(csv.DictReader(stream))
        for actual, expected in zip(summarize(paired), stored, strict=True):
            for field, value in actual.items():
                if isinstance(value, str):
                    self.assertEqual(value, expected[field])
                else:
                    self.assertAlmostEqual(value, float(expected[field]))

    def test_six_isolated_processes_and_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            with ZipFile(root / "MRCLAM_Dataset1.zip", "w") as z:
                for name, data in FILES.items():
                    z.writestr("example/" + name, data)
            trial, out = root / "pass", root / "summary"
            run(root, trial, [1], [1], workers=2, seed=42)
            result = combine([read_pass(trial)])
            render(out, *result)
            self.assertEqual(from_archive(out), result)
            with self.assertRaises(FileExistsError):
                run(root, trial, [1], [1], workers=2, seed=43)
            with (out / "measurements.csv").open(encoding="utf-8") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual([r["method"] for r in rows], list(METHODS))
            for r in rows:
                self.assertGreater(float(r["peak_mib"]), 0)
                self.assertGreater(float(r["wall_s"]), 0)
                self.assertEqual(int(r["samples"]), 3)
            for filename in ("accuracy.png", "resources.png"):
                self.assertEqual((out / filename).read_bytes()[:8], b"\x89PNG\r\n\x1a\n")
