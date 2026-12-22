import unittest

import numpy as np

from cx import isolated_join,place


class CameraTransfer(unittest.TestCase):
    def test_require_all_stages_on_same_branch(self):
        first = np.array([[0.,0.],[1.,2.]])
        carry = np.array([[1.,2.],[1.,4.],[5.,0.]])
        last = np.array([[5.,0.],[6.,0.]])
        chosen = dict(arm="b",branch=-1,shift=0.,pieces=[first,carry,last])
        routes = [[first,first+.01],[carry],[last+.01,last]]
        a,sets = place.memberships([(.2,routes),(.25,routes)],.25,chosen)
        self.assertEqual((3,[[[5],[7],[9]]]),(a,sets))
        paths = np.ones((4,10),np.int32)
        self.assertTrue(place.accepted(a,sets,paths))
        paths[a,7] = 0
        self.assertFalse(place.accepted(a,sets,paths))
        _,changed = place.memberships([(.25,routes)],.25,dict(chosen,pieces=[first,carry+1.e-13,last]))
        self.assertFalse(place.accepted(a,changed,paths))

    def test_different_stops_cannot_share_a_leg(self):
        paths = np.ones((4,12),np.int32)
        paths[0,1] = paths[0,8] = 0
        self.assertFalse(place.accepted(0,[[[0],[1],[2]],[[6],[7],[8]]],paths))

    def test_supplemental_action_cannot_replace_registered_work(self):
        groups = list(isolated_join.groups())
        g8 = [n for _,n,m in groups if m == "cx.join"]
        self.assertEqual(len(g8),36)
        with self.assertRaises(RuntimeError):
            isolated_join.pending("gpuplace",g8[:-1])
        self.assertEqual([("gpuplace","cx.place")],isolated_join.pending("gpuplace",g8))
        self.assertEqual("joinwatch0k",isolated_join.pending("watch0",g8)[0][0])
        self.assertTrue(all(n != "gpuplace" for _,n,_ in groups))
        self.assertNotIn(place.CASE,place.join.CASES)
