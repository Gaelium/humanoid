import unittest
from copy import deepcopy

import numpy as np

from scripts.spread_report import refinement


class Spread(unittest.TestCase):
    def test_two_different_uses_of_edges(self):
        from robot.fold_view import edges
        x=np.array([[0.,0.,.008],[0.,.30,.001],[.24,0.,.001],[.24,.24,.001]])
        state,fields=edges(x,2,True)
        self.assertEqual(set(state),{k for _,k,*_ in fields})
        self.assertAlmostEqual(state["span"],240.)
        self.assertAlmostEqual(state["height"],7.)
        state,fields=edges(x,2,False)
        self.assertGreater(state["hem"],240.)
        self.assertAlmostEqual(state["rise"],4.5)

    def test_no_patch_is_not_zero_motion(self):
        a=dict(initial=dict(dt=1/48000),events=[],metrics=dict(projection=.98,
               drop=dict(coverage=.55),patch_size=[1,1],tracking_mm=[1.,1.],
               hem_span_mm=316.,far_span_mm=320.,peak_jaw_N=4.5))
        b=deepcopy(a)
        b["initial"].update(dt=1/96000)
        self.assertEqual(refinement(a,b),[])
        b["metrics"].update(patch_size=[0,3],tracking_mm=[0.,1.])
        self.assertEqual(refinement(a,b),["patch"])
        b["metrics"].update(patch_size=[2,4],tracking_mm=[1.,3.1],
                            peak_jaw_N=5.41,far_span_mm=314.9)
        self.assertEqual(refinement(a,b),["motion","span","load"])
        b["metrics"]={}
        self.assertEqual(refinement(a,b),["repeat stopped"])
        self.assertEqual(refinement(b,a),["source stopped"])
