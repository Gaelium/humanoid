"""Host-only checks. No Warp, rendering, simulator execution or device initialization."""
import csv
from io import StringIO
import os
import unittest
from unittest.mock import patch

import numpy as np

from cxsense import depthbench as bench, fresh, policy, refresh


class SameOutput:
    def clean(self, image):
        return policy.clean(image)

    def compare(self, first, second):
        result = fresh.direct(first, second)
        return (result["before"], result["pairs"], result["most_lost"], 25 if result["pairs"] else 0), \
            result.get("peak", 0.)


def row(i):
    task, cell = refresh.TASKS[i//5], refresh.CELLS[i % 5]
    result = dict(result="pass", reason="", before=1800, pairs=1740, most_lost=8, peak=4.)
    records = {}
    for j, key in enumerate(refresh.EXPOSURES):
        records[key] = dict(last="second", reference=True, gpu_first=bool((i+j) % 2),
                            direct=bench.direct_record(result, result),
                            clean=dict(cpu="x", gpu="x", different=0, unknown_filled=0, missing=8, kept=12),
                            cpu=dict(clean=2_000_000, direct=10_000_000), gpu=dict(clean=500_000, direct=1_000_000))
    return dict(task=task, cell=cell, image="first", archive="bytes", exposures=records, stable=True, setup_s=0.,
                elapsed_s=0., cpu_s=0., max_rss_kib=100)


class GuardTests(unittest.TestCase):
    def test_guard_rejected_before_import(self):
        with patch.dict(os.environ, {"CX_GPU_GUARDED": "0"}):
            with self.assertRaisesRegex(RuntimeError, "cx.device"):
                bench.guarded_device()

    def test_only_environment_version_differences_allowed_on_export(self):
        control = dict(packages={"mujoco": "3.3.7"}, python="3.10", files_sha256="abc", cases_sha256="xyz")
        new = dict(control, python="3.12", packages={"mujoco": "4.1"})
        self.assertEqual(bench.comparable(control), bench.comparable(new))
        new["files_sha256"] = "xyz"
        self.assertNotEqual(bench.comparable(control), bench.comparable(new))


class ReductionTests(unittest.TestCase):
    def test_coverage_gap_empty_and_exact_threshold(self):
        for counts, reason in [((2000, 1199, 33, 25), "few_pairs"), ((2000, 1599, 31, 25), "coverage"),
                               ((2000, 1600, 31, 25), "local_gap"), ((2000, 1600, 30, 14), "no_patch")]:
            result = bench.classify(counts, 8.5)
            self.assertEqual((result["result"], result["reason"]), ("unknown", reason))
            self.assertNotIn("peak", result)
        self.assertEqual(bench.classify((2000, 1600, 30, 15), 8.)["result"], "pass")
        self.assertEqual(bench.classify((2000, 1600, 30, 15), 8.1)["result"], "changed")

    def test_nonfinite_or_inconsistent_counts(self):
        for counts, peak in [((1200, 1200, 1, 25), 0.), ((2000, 3000, 0, 25), 1.),
                             ((1200, 1200, 0, 26), 1.), ((0, 0, 0, 0), np.nan), ((1200, 1200, 0, 25), 21.)]:
            with self.assertRaises(ValueError):
                bench.classify(counts, peak)

    def test_identical_decision_alone_is_insufficient(self):
        expected = bench.classify((2000, 1600, 30, 15), 5.)
        self.assertTrue(bench.direct_record(expected, dict(expected, peak=5.+1.e-10))["same"])
        for result in (dict(expected, before=1999), dict(expected, peak=5.+1.e-6),
                       dict(expected, result="changed"), dict(expected, reason="other")):
            self.assertFalse(bench.direct_record(expected, result)["same"])
        original = np.array([[0, 2]], np.uint16)
        record = bench.clean_record(original, original+1, original)
        self.assertEqual((record["different"], record["unknown_filled"]), (2, 1))
        self.assertFalse(bench.accepted("clean", record))

    def test_one_pair_host_mock_without_caching_labels(self):
        first, second = next(bench.synthetic())
        result = bench.pair(SameOutput(), first, second, True)
        self.assertTrue(result["gpu_first"])
        for op in bench.OPS:
            self.assertTrue(bench.accepted(op, result[op]))
        expected = {"frame": second.digest, "D": result["direct"]["cpu"]}
        self.assertTrue(bench.reference_check(result, expected))
        self.assertFalse(bench.reference_check(result, dict(expected, frame="mismatch")))


class TableTests(unittest.TestCase):
    def test_all_cases_and_gate_require_determinism_and_all_controls(self):
        rows = [row(i) for i in range(40)]
        meta = dict(identity={}, commit="abc", start="xyz")
        summary = bench.report(meta, "sha", rows)
        self.assertEqual(summary["second_pixels"], 62_914_560)
        self.assertEqual(summary["operations"]["clean"]["ratio"], 4.)
        self.assertTrue(summary["operations"]["direct"]["retain"])
        rows[3]["exposures"]["can"]["clean"]["different"] = 1
        changed = bench.report(meta, "sha", rows)
        self.assertFalse(changed["operations"]["clean"]["retain"])
        self.assertTrue(changed["operations"]["direct"]["retain"])
        rows[3]["stable"] = False
        self.assertFalse(bench.report(meta, "sha", rows)["operations"]["direct"]["retain"])

    def test_export_and_latency(self):
        rows = [row(i) for i in range(40)]
        for r in rows:
            for s in r["exposures"].values():
                s["gpu"]["direct"] = 5_100_000
        times = bench.latency(rows, "direct")
        self.assertGreater(times["ratio"], 1.5)
        self.assertFalse(times["latency_gate"])
        stream = StringIO()
        bench.export(rows, stream)
        stream.seek(0)
        table = list(csv.DictReader(stream))
        self.assertEqual(len(table), 320)
        self.assertTrue(all(None not in r and None not in r.values() for r in table))


if __name__ == "__main__":
    unittest.main()
