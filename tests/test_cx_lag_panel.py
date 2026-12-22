from unittest import TestCase

import numpy as np

from cx import lag_panel
from tests.test_cx_delay import sample,view


class DevicePairs(TestCase):
    def test_chunked_order_no_missing_or_reused_pair(self):
        for n in (2,457,458,910,1500):
            # The shared endpoint at both sides of the first boundary is deliberate.
            a,b = np.arange(n,dtype=np.int32),np.arange(n,n*2-1,dtype=np.int32)
            if n>457:
                b[456] = a[456]
            covered = set()
            first_frames = []
            for first,ix,now,late in lag_panel.chunks(a,b):
                self.assertLessEqual(len(ix),913)
                first_frames.extend(ix[now[1:]].tolist())
                np.testing.assert_array_equal(ix[late],b[first:first+len(late)])
                covered.update(ix.tolist())
            self.assertEqual(covered,set(a)|set(b))
            self.assertEqual(first_frames,a[1:].tolist())

    def test_boundary_referral_without_blanket_support(self):
        y,now,late = sample()
        y[7,0] = .000251
        native = y.copy()
        native[7,0] -= .000002
        data = dict(native=view(native),host=view(y),gpu=view(y))
        data["gpu"]["counts"][:,:,2] = 1
        decision = np.zeros((4,3))
        decision[:,2] = 2
        decision[2] = [1.,1.004,6.]
        outcome = lag_panel.score(data,now,late,y,decision,np.zeros(4,bool))
        self.assertEqual(outcome["candidate"]["kept"],3)
        self.assertEqual(outcome["candidate"]["missed"],[])
        self.assertTrue(outcome["candidate"]["higher_coverage"])
        self.assertEqual(outcome["response_mismatches"],[3])
        self.assertFalse(outcome["within_all"])
        decision[2,2] = 2.
        with self.assertRaises(RuntimeError):
            lag_panel.score(data,now,late,y,decision,np.zeros(4,bool))

    def test_repeatable_far_miss_veto(self):
        y,now,late = sample()
        native = y.copy()
        native[[1,5],22] = .3
        views = dict(native=view(native),host=view(y),gpu=view(y))
        result = lag_panel.score(views,now,late,y,np.zeros((4,3)),np.zeros(4,bool))
        self.assertEqual(result["candidate"]["missed"],[1])
        self.assertEqual(result["candidate"]["positive_retained"],0)
