"""Read-only diagnostics cannot move the 8 mm scorer or score a release frame."""
import unittest

import numpy as np

from cx import mug_hold as hold, mug_opening


class MugHold(unittest.TestCase):
    def test_g9_gap_bound_is_strict_and_uses_both_jaws(self):
        check = mug_opening.envelope
        self.assertEqual(check([720,721],[696,720,745],25)["possible"],[])
        result = check([720,721],[695,696,745,746],25)
        self.assertEqual(result["possible"],[0,3])
        self.assertEqual(result["upper_bound_mm"],2.6)
        self.assertEqual(result["closing_range_mm"],[72.,72.1])
        self.assertEqual(result["carry_range_mm"],[69.5,74.6])
        for a,b in (([],[1]),([1],[]),([720],[720.2]),([1],[np.nan]),([1],[True])):
            with self.assertRaises(RuntimeError):
                check(a,b,25)

    def test_exclude_grip_and_release_and_require_every_phase(self):
        phases = ["Grip","Lift","Lift","Transfer","Place","Release"]
        self.assertEqual(hold.carry(phases).tolist(), [1,2,3,4])
        for bad in (phases[1:], phases[:-1], phases[:3]+phases[4:],
                    phases[:2]+["Release"]+phases[2:], phases[:4]+phases[1:],
                    ["Grip","Lift","Place","Transfer","Release"]):
            with self.subTest(phases=bad),self.assertRaises(RuntimeError):
                hold.carry(bad)

    def test_fixed_grip_and_relative_rotation(self):
        # A 90 degree roll with a 10 mm lever, then 2 mm vertical displacement.
        quarter = np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
        rotation = np.stack([np.eye(3),quarter,quarter])
        offset = np.array([[10.,0.,0.],[10.,0.,0.],[10.,0.,-2.]])
        shift,turn = hold.split(offset,rotation)
        np.testing.assert_array_equal(shift,[[0,0,0],[0,0,0],[0,0,2]])
        np.testing.assert_array_equal(turn,[[0,0,0],[10,-10,0],[10,-10,0]])
        for bad in (-rotation, 1.0001*rotation, rotation[:2]):
            with self.assertRaises(RuntimeError):
                hold.split(offset,bad)
        offset[0,2] = np.nan
        with self.assertRaises(RuntimeError):
            hold.split(offset,rotation)

    def test_first_support_is_distinct_from_threshold_and_first_loss(self):
        rows = [dict(phase=p,time_s=i*.05,proxy_mm=x,reconstruction_mm=0.,
                     pads=2-int(i==2),support=i in (0,4)) for i,(p,x) in enumerate(
                         zip(["Lift","Transfer","Place","Place","Place"],[0.,7.,8.,8.1,9.],strict=True))]
        d = hold.summary(rows)
        self.assertIs(d["landing"],rows[4])
        self.assertIs(d["first_above_8"],rows[3])
        self.assertIs(d["first_pad_loss"],rows[2])
        self.assertIs(d["airborne_place"],rows[3])
        self.assertEqual(d["by_phase"]["Place"]["sample_count"],3)
        self.assertEqual(d["by_phase"]["Place"]["fewer_than_two_pads"],1)
        self.assertIsNone(hold.summary(rows[:3])["first_above_8"])
