"""Synthetic IK panel, sign, precision and timing checks, CUDA hidden."""
from unittest import TestCase

import numpy as np
from cx import ik_bench as bench, ik_panel as panel


class Grouped(TestCase):
    def test_cap_and_sample_count(self):
        q = np.array([0., 0., 0., 0., 0., 0.])
        target = q.copy()
        target[0] = .0181
        poses, counts, kinds = panel.densify([(q, target, k, k%2) for k in range(163)])
        self.assertEqual(poses.shape, (panel.CAP*5, 7))
        self.assertEqual(counts.tolist(), [5]*panel.CAP)
        self.assertEqual(poses[0, 6], 0)
        self.assertEqual(poses[-1, 6], 162)
        self.assertEqual(poses[-1, 0], target[0])
        self.assertEqual(kinds[-1], 0)
        target[3] = .001
        with self.assertRaises(ValueError):
            panel.densify([(q, target, 0., 0)])

    def test_compare_retains_decision_changes_at_epsilon(self):
        ref = dict(minimum=np.array([0., -1.e-16, 2., -.4]))
        x = dict(minimum=np.array([-1.e-16, 0., 2., -.4]))
        self.assertFalse(bench.compare(ref,x)["passed"])
        self.assertEqual(bench.compare(ref,x)["changes"]["minimum"], dict(gains=1,losses=1))
        x["minimum"][1] = np.nan
        with self.assertRaises(ValueError):
            bench.compare(ref, x)

    def test_retention_needs_agreement_speed_and_all_repeats(self):
        records = [dict(method=m, wall_s=2. if m == "vector" else 1.,
                        cpu_s=.8, kernel_ms=.02, digest=m, comparison=dict(passed=True))
                   for m in bench.METHODS for _ in range(bench.REPS)]
        self.assertTrue(bench.summary(records)["offer_shadow"])
        records[-1]["digest"] = "changed"
        self.assertFalse(bench.summary(records)["offer_shadow"])
        with self.assertRaises(ValueError):
            bench.summary(records[:-1])

    def test_partition_requires_complete_lines(self):
        data = dict(stations=np.zeros((7,7)), counts=np.array([3,4]),
                    kind=np.array([1,0]), geometry=None)
        cases = [dict(seed=i, stations=i, lines=1) for i in (3,4)]
        values = list(bench.split(data,cases))
        self.assertEqual([r["counts"][0] for _,r in values], [3,4])
        cases[0]["stations"] += 1
        with self.assertRaises(ValueError):
            list(bench.split(data,cases))
