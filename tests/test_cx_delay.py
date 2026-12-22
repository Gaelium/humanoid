from unittest import TestCase

import numpy as np

from cx import delay


def sample():
    y = np.zeros((8,25))
    y[:,3] = 1.
    return y,np.array([0,1,2,3,4]),np.array([5,6,7,4])


def view(y):
    omega = np.zeros((20,len(y),3))
    omega[-1] = y[:,22:]
    return dict(features=y,counts=np.zeros((20,len(y),3),np.int32),omega=omega)


class Delay(TestCase):
    def test_alias_needs_distinct_original_commands(self):
        _,now,late = sample()
        ctrl = np.ones((8,3))
        ctrl[5,0] += 1.e-11
        ctrl[6,0] -= 1.e-5
        self.assertEqual(delay.aliases(dict(ctrl=ctrl),now,late).tolist(),[True,False,False,False])

    def test_unmodified_boundaries_and_signed_quaternion(self):
        y,now,late = sample()
        y[5,3] = -1.
        y[6,0] = .00025
        y[7,15] = -.000375
        np.testing.assert_allclose(delay.ratios(y,now,late),[0.,1.,1.5,0.])
        self.assertEqual(delay.responses(y,now,late),{3})
        y[5,20] = -.0501
        y[6,24] = .101
        self.assertEqual(delay.responses(y,now,late),{1,2,3})

    def test_device_referrals_either_member_and_both_band_edges(self):
        y,now,late = sample()
        counts = view(y)["counts"]
        counts[:,5,2] = 1
        counts[8:,1,1] = 1
        counts[10:,2,1] = 2
        masks = delay.review_masks(counts,np.array([2.,.9,1.1,0.]),np.array([0,0,0,1],bool),now,late)
        self.assertEqual(masks.tolist(),[3,5,4,4])

    def test_unresolved_native_disagreement_even_with_equal_response(self):
        y,now,late = sample()
        native = y.copy()
        native[[1,5],24] = .22
        views = dict(native=view(native),host=view(y),gpu=view(y))
        decisions = np.zeros((4,3))
        decisions[0,2] = 2.
        result = delay.classify_pairs(views,now,late,y,decisions)
        self.assertEqual(result["response_mismatches"],[])
        self.assertEqual(result["failed_worlds"],[1,5])
        self.assertEqual(result["contrasts"]["native_host"]["disjoint_angular_limits"],2)
        self.assertEqual(result["routing"]["transition"]["missed"],[1])
        self.assertEqual(result["routing"]["support"]["missed"],[])
        self.assertFalse(result["within_all"])

    def test_final_rate_must_match_recorded_substep(self):
        y,now,late = sample()
        views = dict(native=view(y),host=view(y),gpu=view(y))
        views["native"]["omega"][-1,0,1] = .21
        with self.assertRaises(RuntimeError):
            delay.classify_pairs(views,now,late,y,np.zeros((4,3)))

    def test_pair_can_fail_even_when_all_members_pass(self):
        y,now,late = sample()
        y[7,0] = .000251
        native = y.copy()
        native[7,0] -= .000002
        views = dict(native=view(native),host=view(y),gpu=view(y))
        decision = np.zeros((4,3))
        decision[2] = [1,1.004,4]
        out = delay.classify_pairs(views,now,late,y,decision)
        self.assertEqual(out["failed_worlds"],[])
        self.assertEqual(out["response_mismatches"],[3])
        self.assertEqual(out["routing"]["support"]["missed"],[3])
        self.assertEqual(out["routing"]["review"]["missed"],[])
        self.assertFalse(out["within_all"])
        decision[2,0] = 0.
        with self.assertRaises(RuntimeError):
            delay.classify_pairs(views,now,late,y,decision)
