"""Grid fixtures, including isolated peaks between the monitor's samples."""
import unittest

import numpy as np

from cxsense.step_clock import Grid, GRIDS_NS
from cxsense.step_metrics import MODES, METHODS, decide, observations
from cxsense.step_prefix import normalize


class Loads(unittest.TestCase):
    def test_duration_invariance_and_sampling(self):
        for ns in GRIDS_NS:
            g = Grid(ns)
            r = np.zeros((g.end-g.grip, 5))
            r[:, 0] = 9.81
            r[1:1+g.factor, 0] += 12.
            r[-g.index(3):, 1:] = .1
            result = observations(r, 1., g)
            self.assertEqual(result["phases_over"], g.factor)
            self.assertEqual(result["excursions"], 1)
            self.assertAlmostEqual(result["longest_ms"], .25)
            self.assertAlmostEqual(result["above_weight_Ns"], .003)
            self.assertAlmostEqual(result["above10_Ns"], .0005)
            self.assertAlmostEqual(result["rolling_ms_peak_N"], 3.)
            self.assertAlmostEqual(result["remaining_ms"], 3.)
            self.assertAlmostEqual(result["inherited_N"], 0.)
            self.assertAlmostEqual(result["peak_s"], 13.5+g.dt)

    def test_startup_clip_and_right_edge(self):
        g = Grid(GRIDS_NS[0])
        r = np.zeros((g.end, 5))
        r[:g.index(300), 0] = 109.81
        r[-3:, 0] = 21.81
        result = observations(r, 1., g, 0)
        self.assertEqual(result["initial_excess_N"], 100.)
        self.assertAlmostEqual(result["peak_N"], 12.)
        self.assertAlmostEqual(result["longest_ms"], .75)
        self.assertIsNone(result["all_pads_s"])
        for bad in (r[:-1], np.full_like(r, np.inf), -r):
            with self.assertRaises(ValueError):
                observations(bad, 1., g, 0)

    def test_inference_requires_all_controls(self):
        rows = [dict(profile=mode, method=method, ns=ns, grip=dict(peak_N=9.9, above_weight_Ns=.1),
                     warnings=[0]*8, reference_exact=True, acquired_ms=110.)
                for mode in MODES for method in METHODS for ns in GRIDS_NS]
        self.assertTrue(decide(rows)["consistent"])
        with self.assertRaises(ValueError):
            decide(rows[:-1])
        rows[0]["grip"]["peak_N"] = 10.01
        self.assertFalse(decide(rows)["consistent"])
        self.assertFalse(decide(rows)["by_speed"]["native"]["threshold_agrees"])
        rows[0]["grip"]["peak_N"] = 9.9
        rows[-1]["grip"]["above_weight_Ns"] = .12
        self.assertFalse(decide(rows)["consistent"])
        rows[-1]["grip"]["above_weight_Ns"] = .1
        rows[0]["acquired_ms"] = 105.
        self.assertFalse(decide(rows)["consistent"])
        rows[3]["reference_exact"] = False
        with self.assertRaisesRegex(ValueError, "replay"):
            decide(rows)

    def test_timestep_only(self):
        for ns in GRIDS_NS:
            g = Grid(ns)
            self.assertEqual(normalize(f'<option timestep="{g.dt}"/>', g), '<option timestep="0.00025"/>')
            with self.assertRaises(ValueError):
                normalize('<option timestep="0.0001"/>', g)


if __name__ == "__main__":
    unittest.main()
