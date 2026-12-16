"""Recompute all paired policy deltas from the two optical runtimes."""
import json
from unittest import TestCase

from cxsense import pairs, stats
from tests.test_cxsense_view03 import FOLDER, rebuild, records


class RayTransfer(TestCase):
    def test_paired_reconstruction(self):
        report = json.loads((FOLDER/"cxview04.json").read_text())
        original = json.loads((FOLDER/"cxview03.json").read_text())
        self.assertEqual(report["spec"]["control"], original["rows_sha256"])
        control = {(r["task"],r["cell"],r["profile"],r["method"]):r
                   for r in records("cxview01.csv")+records("cxview03.csv")}
        current = records("cxview04.csv")
        self.assertEqual(len(current), 4260)
        for r in current:
            old = control[r["task"], r["cell"], r["profile"], r["method"]]
            self.assertEqual((r["legacy_target"],r["legacy_scene"]), (old["target"],old["scene"]))
            self.assertEqual(r["verified"], "1")
        scores = rebuild(current)
        self.assertEqual(scores, report["results"])
        self.assertEqual(pairs.decisions(scores), report["gates"])
        for p, group in report["legacy"].items():
            for method, metrics in group["endpoints"].items():
                rows = [r for r in current if r["profile"] == p and r["method"] == method]
                def obs(key):
                    return {(r["task"],r["cell"]):int(r[key]) for r in rows}
                for key, expected in metrics.items():
                    self.assertEqual(stats.paired(obs(key), obs("legacy_"+key)), expected)

    def test_acceleration_scope(self):
        r = json.loads((FOLDER/"cxview04.json").read_text())
        m = r["measurements"]
        self.assertTrue(m["verified"])
        self.assertEqual((m["matched"], m["n"], m["first"]), (2130,2130,1065))
        self.assertEqual(m["rays"], 2130*512*384)
        for key in ("mask", "outside", "article", "different"):
            self.assertEqual(m[key], 0)
        self.assertLessEqual(m["max_m"], 1.e-8)
        self.assertGreater(m["label"], 0)  # No claim of interchangeable part IDs.
        self.assertEqual(m["secondary_cpu_rays"], m["secondary_cuda_path_rays_on_cpu"])
        self.assertGreater(m["secondary_cpu_rays"], 0)
        self.assertEqual(r["device_ratio"], m["cpu_ns"]/m["cuda_ns"])
        self.assertEqual(r["accelerate_unmasked"], m["verified"] and r["device_ratio"] >= 1.10)
        self.assertTrue(r["gates"]["consider_static_action"])
        self.assertFalse(r["gates"]["stationarity"])
