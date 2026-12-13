import json
import unittest

import numpy as np

from robot.fingers import tips,distance
from robot.fold_path import palms,request
from robot.ledger import ROOT
from robot.pad_shape import swept_mesh
from robot.run import expand
from robot.section_depth import depth_range
from scripts.fillet_trials import cases,controls,instrumented


class SweptTip(unittest.TestCase):
    def test_trajectory_and_clearance(self):
        rows=list(cases())
        self.assertEqual(expand(json.loads((ROOT/"scenes/fillet.json").read_text())),rows)
        self.assertEqual(expand(json.loads((ROOT/"scenes/filletload.json").read_text())),instrumented())
        self.assertEqual(instrumented(),[dict(c,observe_rejection=True) for c in rows])
        refs=list(controls())
        self.assertEqual(len(rows),21)
        for c in rows:
            d=refs[c["face_case"]]
            tip=tips(c)[0]
            prior=tips(d)[0]
            self.assertFalse(tip.drive)
            self.assertEqual((tip.kz,tip.mu),(prior.kz,prior.mu))
            self.assertIn(tip.half[1],(prior.half[1],prior.half[1]+prior.half[0]))
            times=np.arange(0.,9.8,.01)
            q=request(c,times)
            np.testing.assert_array_equal(q,request(d,times))
            np.testing.assert_array_equal(palms(c,q),palms(d,q))

    def test_vertices_and_arc_error(self):
        shapes={tips(c)[0] for c in cases()}
        self.assertEqual(len(shapes),5)
        pose=np.r_[np.zeros(6),1.]
        for tip in shapes:
            v,f=swept_mesh(tip.half)
            np.testing.assert_allclose(v.max(axis=0),tip.half)
            np.testing.assert_allclose(distance(v,pose,tip),0.,atol=1.e-12)
            a,b,c=v[f].transpose(1,0,2)
            dots=np.einsum("ij,ij->i",np.cross(b-a,c-a),a)
            self.assertTrue((dots>0).all())
            self.assertTrue(np.min(distance((a+b+c)/3.,pose,tip))>-.000030)

    def test_corner_slack(self):
        t=np.array([[0.,14.,-29.],[0.,22.,-21.],[3.,22.,-22.]])
        result=depth_range(t,(8.,22.,29.),"fillet",1)
        self.assertLessEqual(result["sampled_mm"],0.)
        self.assertGreater(result["lower_mm"],2.)
        self.assertLess(result["upper_mm"]-result["lower_mm"],.000011)
        with self.assertRaises(ValueError):
            tips(dict(gripper="capsule",span=.018))
