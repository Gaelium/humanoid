"""Synthetic checks for cxcloth10 timing, response layout and acceptance gates."""
import unittest
import numpy as np

from cxcloth.coupled_speed import (
    CELLS, COUNT, REPS, acceleration, compare_replies, measure, timing_report, validate,
)


def one(i):
    out = np.zeros((2, 3, 3))
    out[0, 2, 0] = (.01*i)
    return out


class Matched(unittest.TestCase):
    def test_batch_clock_and_response_order(self):
        class Guard:
            calls = 0

            def check(self):
                self.calls += 1
        guard = Guard()
        def extra():
            return np.zeros((2, 3)), np.zeros((5, 2, 3))
        plans = [(np.arange(6), one, extra)]*len(CELLS)
        out, stats = measure(plans, guard, capture=True)
        self.assertEqual(guard.calls, 6)
        self.assertEqual(out["replies"].shape, (24, 2, 3, 3))
        self.assertEqual(out["memory2"].shape, (6, 5, 2, 3))
        self.assertGreater(stats["wall_s"], 0.)
        records = [dict(stationary_N=[[0., 0.], [.01, 0.], [.02, 0.]])]*4
        self.assertTrue(validate(out, records)["valid"])
        out["replies"][5, 1, 2, 1] = 1.e-12
        self.assertFalse(validate(out, records)["valid"])

    def test_both_wrenches_and_normal_columns(self):
        b = np.zeros((COUNT, 2, 3, 3))
        a = b.copy()
        a[0, 1, 0, 1] = 4.e-6
        self.assertEqual(compare_replies(a, b)["within"], COUNT)
        a[1, 1, 1, 2] = 6.e-7
        a[2, 0, 2, 0] = 6.e-6
        self.assertEqual(compare_replies(a, b)["failed"], [1, 2])
        a[10, 1, 0, 0] = np.nan
        with self.assertRaises(ValueError):
            compare_replies(a, b)

    def test_warm_and_setup(self):
        gpu = timing_report([dict(wall_s=v, cpu_s=.5) for v in (10., 1., 3., 1., 1., 2.)], 3.)
        cpu = timing_report([dict(wall_s=3., cpu_s=2.)]*(REPS+1), 1.)
        self.assertEqual(gpu["inclusive_first_s"], 13.)
        self.assertEqual(gpu["warm_median_s"], 1.)
        self.assertEqual(cpu["warm_cpu_s"], 2.)
        self.assertEqual(acceleration(gpu, cpu)["first_faster_or_equal_batch"], 6)
        self.assertEqual(acceleration(gpu, cpu)["warm_ratio"], 3.)
        self.assertEqual(acceleration(cpu, gpu)["first_faster_or_equal_batch"], 1)
        self.assertIsNone(acceleration(dict(cpu, inclusive_first_s=20.), gpu)["first_faster_or_equal_batch"])
        with self.assertRaises(ValueError):
            timing_report([], 1.)
