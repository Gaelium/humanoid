"""Cheap deterministic geometry controls independent of measured states."""
import unittest

import numpy as np

from cxcloth.geometry import initial, lobes, overlaps, specimen
from cxcloth.measure import CLAMP, SAMPLE


class GeometryChecks(unittest.TestCase):
    def test_matched_rims(self):
        for h in (.005, .0025):
            a, b = specimen(h), specimen(h, "bands")
            self.assertNotEqual(len(a.uv), len(b.uv))
            for r in (CLAMP, SAMPLE):
                def ring(s):
                    return s.uv[np.abs(np.linalg.norm(s.uv, axis=1)-r) < 1e-10]
                np.testing.assert_array_equal(ring(a), ring(b))
            for sheet in (a, b):
                self.assertEqual(int(sheet.line.sum()), round(2*np.pi*CLAMP/h))
                self.assertAlmostEqual(sheet.area.sum(), np.pi*SAMPLE**2, delta=2e-5)
                x = initial(sheet)
                self.assertLess(np.max(np.abs(x[sheet.held, 2])), 1e-15)
                self.assertTrue(np.array_equal(x, initial(sheet)))

    def test_lobes(self):
        s = specimen(.01)
        x = initial(s)
        self.assertEqual(lobes(s, x), 0)
        phi = np.arctan2(s.uv[:, 1], s.uv[:, 0])
        x[:, :2] *= 1.+.05*np.cos(6*phi[:, None])
        self.assertEqual(lobes(s, x), 6)

    def test_noncoplanar_and_coplanar_contacts(self):
        tri = np.arange(6).reshape(2, 3)
        top = np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]])
        across = np.array([[.2, .3, -.1], [.2, .3, .1], [.3, .4, .1]])
        for other, expected in (
                (across, 1), (across+[.55, .55, 0.], 0),
                (top+[.1, .1, 0.], 1), (top+[.7, .7, 0.], 0),
                (top+[0., 0., 1e-6], 0), (top+[.5, .5, 0.], 1)):
            self.assertEqual(overlaps(np.vstack((top, other)), tri), expected)
        self.assertEqual(overlaps(top, np.array([[0, 1, 2], [2, 1, 0]])), 0)
        with self.assertRaises(ValueError):
            overlaps(np.vstack((top, top*0)), tri)


class ScheduleChecks(unittest.TestCase):
    def test_fixed_unique_schedule(self):
        from cxcloth.study import PHASES, schedule
        groups = [schedule(phase) for phase in PHASES]
        self.assertEqual([len(g) for g in groups], [4, 32, 6, 6])
        keys = {case.key for group in groups for case in group}
        self.assertEqual(len(keys), 48)
        self.assertTrue(all(case.fabric == "F5" for case in groups[0]))
        with self.assertRaises(ValueError):
            schedule("unknown")

    def test_failures_stay_in_denominator(self):
        from cxcloth.compare import paired, quality
        before = [dict(fabric=f"C{i}", measured=i*.01, predicted=i*.01,
                       error=0., within=True, qualified=True) for i in range(9)]
        after = [r.copy() for r in before]
        after[3].update(qualified=False, within=False)
        scores = quality(after)
        self.assertEqual(scores["n"], 9)
        self.assertEqual(scores["within_0.05"], 8)
        self.assertFalse(scores["passes"])
        self.assertIsNone(scores["mae"])
        stats = paired(before, after)
        self.assertEqual(stats["losses"], 1)
        self.assertAlmostEqual(stats["net_fraction"], -1/9)
        with self.assertRaises(ValueError):
            paired(before, after[::-1])
