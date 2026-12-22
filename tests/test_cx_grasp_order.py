"""Reject mixed-arm reach, changed grip order, dropped alternatives and out-of-bounds device input."""
from unittest import TestCase
from unittest.mock import patch
import numpy as np

from cx import grasp_order as order


class GraspOrder(TestCase):
    def test_one_branch_must_satisfy_all_conditions(self):
        gap = np.full((4,3),.012)
        roles = np.array([[1,2,3],[1,2,3]],np.int32)
        margin = np.ones((4,4))
        def tier():
            return int(order.tiers(margin,gap,roles)[0])
        self.assertEqual(tier(),0)
        gap[:,0] = .008
        gap[:,1] = .002
        gap[:,2] = .0008
        self.assertEqual(tier(),0)
        gap[:,0] = .0025
        self.assertEqual(tier(),1)
        margin[:2,1] = -1.e-12
        gap[2:,1] = .0019
        self.assertEqual(tier(),2)
        margin[0,0] = margin[1,3] = -1.e-12
        self.assertEqual(tier(),3)
        gap[2:,1] = .003
        gap[2:,2] = .00079999
        self.assertEqual(tier(),3)
        gap[3,2] = .0008
        self.assertEqual(tier(),1)
        gap[3,0] = .002499
        self.assertEqual(tier(),3)

    def test_grip_major_then_branch_order(self):
        gap = np.zeros((12,3))
        margin = np.ones((4,12))
        roles = np.array([[1,2,3],[1,3,2]],np.int32)
        gap[5] = (.012,.0009,.003)
        gap[8] = (.012,.003,.0009)
        self.assertEqual(order.tiers(margin,gap,roles).tolist(),[3,3,0])
        gap[6] = gap[5]
        self.assertEqual(order.tiers(margin,gap,roles).tolist(),[3,0,0])
        margin[2,4] = -1.
        self.assertEqual(order.tiers(margin,gap,roles).tolist(),[3,3,0])

    def test_first_search_is_a_stable_permutation(self):
        ids = order.permutation(np.asarray([3,1,3,2,1,0],np.int32)).tolist()
        self.assertEqual(ids,[5,1,4,3,0,2])
        with patch.object(order,"labels",return_value="a"):
            self.assertEqual(order.prioritize("abcdef",ids,"a"),list("fbedac"))
            for bad in (ids[:-1],ids[:-1]+[0],ids[:-1]+[2.],ids[:-1]+[6]):
                with self.assertRaises(RuntimeError):
                    order.prioritize("abcdef",bad,"a")
            with self.assertRaises(RuntimeError):
                order.prioritize("abcdef",ids,"b")
        for bad in ([4],[-1],[],[0]*1025):
            with self.assertRaises(RuntimeError):
                order.permutation(np.asarray(bad,np.int32))
