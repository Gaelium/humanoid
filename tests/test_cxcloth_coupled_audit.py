"""Independent channels and temporal gates for a completed prefix audit."""
import unittest

import numpy as np

from cxcloth.coupled_audit import FIRST, LAST, check_observation, check_motion, check_closure


class Audit(unittest.TestCase):
    def test_sample_uses_matching_finger_and_strongest_lower(self):
        reaction = np.zeros((2, 3, 3))
        reaction[:, 2, :2] = [[.05, 0.], [0., .01]]
        row = dict(tick=38200, lower_N=.01, edge_x_mm=0., body_x_mm=0., edge_up_mm=0., front_up_mm=0.,
                   inboard=dict(exchange_N=.05, sampled_N=.052, matched=True, relative_mm_s=4., along_mm_s=-3.),
                   outboard=dict(exchange_N=0., sampled_N=0., matched=False, relative_mm_s=None, along_mm_s=None))
        check_observation(row, 38200, reaction)
        with self.assertRaises(ValueError):
            check_observation(row, 38200, reaction[::-1])
        with self.assertRaises(ValueError):
            check_observation(row, 38220, reaction)
        row["inboard"]["along_mm_s"] = 5.
        with self.assertRaises(ValueError):
            check_observation(row, 38200, reaction)

    def test_gap_in_contact_and_sustained_edge_motion(self):
        point = dict(exchange_N=.1, matched=True, relative_mm_s=5., along_mm_s=-4.)
        idle = dict(exchange_N=0., matched=False, relative_mm_s=None, along_mm_s=None)
        rows = [dict(lower_N=0., front_up_mm=0., edge_x_mm=4. if i < 5 else 0., body_x_mm=0.,
                     inboard=point if i in (0, 1, 2, 4, 5, 6) else idle, outboard=idle) for i in range(450)]
        edge = dict(inward_mm=4., outward_mm=0., inward_20ms=True, outward_20ms=False)
        body = dict(inward_mm=0., outward_mm=0., inward_20ms=False, outward_20ms=False)
        probe = dict(samples=450, lower_peak_N=0., front_peak_up_mm=0., edge=edge, body=body,
                     inboard=dict(coverage=1., observations=6, paired_ms=20, loaded_path_mm=.1,
                                  closing_path_mm=-.08, resolved=True),
                     outboard=dict(coverage=None, observations=0, paired_ms=0, loaded_path_mm=0.,
                                   closing_path_mm=0., resolved=False))
        check_motion(rows, probe)
        rows[3]["edge_x_mm"] = 3.99
        with self.assertRaises(ValueError):
            check_motion(rows, probe)

    def test_acquisition_decision_and_clock(self):
        q = np.zeros((LAST+1-FIRST, 2, 3, 3))
        q[-481:-41:20, :, 2, 0] = .05
        acquisition = [.05]*22+[0.]*2
        score = dict(closure_ticks=6400, lower_peak_N=0., bilateral_50mN=22, acquisition_50mN=22,
                     bite=22/24, carry_eligible=True, peak_N=[.05]*2, ticks_above_mN=[22]*2,
                     normal_mNs=[.275]*2, preimpact=dict(ticks=4978, peak_N=[0.]*2,
                     ticks_above_mN=[0]*2, normal_mNs=[0.]*2, dropouts=[4978]*2))
        self.assertEqual(check_closure(q, acquisition, score), 22)
        with self.assertRaises(AssertionError):
            check_closure(q, acquisition[::-1], score)
        score["carry_eligible"] = False
        with self.assertRaises(ValueError):
            check_closure(q, acquisition, score)
