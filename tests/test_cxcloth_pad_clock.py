"""Check solver clock and pad coverage without running Warp or opening a local journal."""
import unittest

import numpy as np

from cxcloth.pad_clock import measure


class ClockTests(unittest.TestCase):
    def test_absolute_phase_offset_not_block_offset(self):
        force = np.zeros((41, 2))
        force[1, 0] = 1.
        force[20, 1] = 4.
        force[21, 0] = 2.
        q = measure(force, 19)
        self.assertEqual((q["tick"], q["phase"], q["pad"]), (39, 19, 1))
        self.assertEqual((q["peak_N"], q["sample_N"], q["missed_pct"]), (4., 2., 50.))
        self.assertEqual((q["ms_mean_peak_N"], q["minimum_phase_N"], q["phase_hits_95"]), (1., 0., 1))
        self.assertEqual((q["pad0_Ns"], q["pad1_Ns"]), (3./4000, 4./4000))

    def test_all_phases_and_absent_contacts(self):
        quiet = np.zeros((20, 2))
        self.assertEqual(measure(quiet)["phase_hits_95"], 0)
        self.assertEqual(measure(quiet+1.)["phase_hits_95"], 20)
        for bad in (quiet[:19], quiet[:, 0], quiet-1., quiet+np.nan):
            with self.assertRaises(ValueError):
                measure(bad)
