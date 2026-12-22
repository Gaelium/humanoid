from types import SimpleNamespace
from unittest import TestCase

import numpy as np

from cx import grasp_clearance, grasp_scan as scan
from tests import test_cx_grasp_clearance as examples


class AxisTest(TestCase):
    def test_boundaries_and_order(self):
        a = np.zeros((6,3))
        a[1,2] = .012
        a[2,1] = np.nextafter(.012,0.)
        a[3,0] = np.nextafter(.012,1.)
        a[4,2] = -.012
        a[5] = -.01199
        i,j = np.zeros(6,dtype=int),np.array([5,4,3,2,1,5])
        self.assertEqual(scan.near(a,np.zeros_like(a),i,j,.012,True).tolist(),[0,3,5])
        a[1,2] = np.nan
        with self.assertRaises(RuntimeError):
            scan.near(a,np.zeros_like(a),i,j,.012)

    def test_full_maximum(self):
        rng = np.random.default_rng(502)
        i,j = np.triu_indices(29,1)
        for scale in (0.,1e-3,.2,1.,10.,1e6):
            p = rng.normal(size=(29,3))*scale
            h = rng.uniform(1e-6,.15,size=p.shape)
            t = scan.near(p,h,i,j,.012,True)
            self.assertTrue(np.all(t[:-1]<t[1:]))

    def test_selected_arrays_and_exceptions(self):
        w = examples.EarlyExclusionTest.scene()
        c = grasp_clearance.Clearance(w,True)
        w.v.geom_xmat = np.tile(np.eye(3).reshape(1,-1),(5,1))
        w.v.geom_xpos = np.zeros((5,3))
        w.v.geom_xpos[4,2] = 1.
        w.box_size = np.full((5,3),.01)
        w.box_a,w.box_b,w.box_i,w.box_j = c.selected
        result = scan.contacts(lambda w:w.contacts(),w,c)
        self.assertEqual(result,[(0,3,.001),(2,3,.001)])
        def stop(w):
            raise ValueError
        with self.assertRaises(ValueError):
            scan.contacts(stop,w,c)
        for have,expect in zip((w.box_a,w.box_b,w.box_i,w.box_j),c.selected,strict=True):
            self.assertIs(have,expect)
        c.calls = 1
        self.assertEqual(scan.counts(c),dict(pairs=3,near=2))
        with self.assertRaises(RuntimeError):
            scan.counts(SimpleNamespace(compare=True,scans=2,calls=1,admitted=3))
