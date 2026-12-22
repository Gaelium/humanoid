import unittest

import numpy as np

from cx import panel_sweep as sweep


class Panels(unittest.TestCase):
    def test_face_corner_skew_edge_and_axis_crossing(self):
        a = np.array([[2.,0.,0.],[2.,2.,2.],[1.,2.,0.],[-2.,0.,0.],[0.,.75,0.],
                      [2.,-3.,0.],[-3.,1.,1.]])
        b = np.array([[3.,2.,0.],[3.,2.,2.],[2.,1.,0.],[2.,0.,0.],[.5,.75,0.],
                      [2.,3.,0.],[3.,1.,1.]])
        target = [1.,np.sqrt(3.),np.sqrt(.5),-1.,-.25,1.,0.]
        for p,q in [(a,b),(b,a),(-a,-b)]:
            gap,inside = sweep.segments(p,q,np.ones_like(a))
            np.testing.assert_allclose(target,gap,atol=1.e-12)
            np.testing.assert_array_equal(inside,[0,0,0,1,1,0,1])

    def test_shallow_diagonal_slice_through_corner(self):
        a = np.array([[.4,1.4,0.]])
        b = np.array([[1.4,.4,0.]])
        values,through = sweep.segments(a,b,np.ones_like(a))
        np.testing.assert_allclose(values,[-.2/np.sqrt(2.)],atol=1.e-12)
        self.assertTrue(through[0])

    def test_rotating_link_slide_and_two_shape_bound(self):
        # Capsule center lies one metre from a hinge. Two opposite rotations
        # can move the tip through the panel even with endpoints outside it.
        q = np.array([[0.,-.01],[.001,.01],[0.,.02]])
        d = dict(q=q,links=np.array([0,1]),gp=np.array([[0.,0.,0.],[1.,0.,0.]]),
                 body=np.array([[0,-1,0],[0,0,2]]),joints=np.array([[2,0],[3,1]]),
                 size=np.array([[.01,.4,.4],[.01,.1,0.]]),axis=np.array([[1.,0.,0.],[0.,0.,1.]]),
                 bp=np.zeros((2,3)),offset=np.zeros((2,3)),zero=np.zeros(2),
                 first=np.array([0]),second=np.array([1]),panel=np.array([0]),capsule=np.array([1]))
        _,coef = sweep.levers(d)
        np.testing.assert_allclose(coef,[[1.,1.11]])
        lower = sweep.intervals(q,np.array([[.009],[.009],[.012]]),coef)
        np.testing.assert_allclose(lower,[[-.0026],[.00295]])

    def test_refuse_free_orientation_change(self):
        d = dict(q=np.array([[0.,0.,1.,1.,0.,0.,0.],[0.,0.,1.,0.,1.,0.,0.]]),
                 links=np.array([1]),gp=np.zeros((1,3)),body=np.array([[0,-1,0],[0,0,1]]),
                 joints=np.array([[0,0]]),size=np.array([[.01,.1,0.]]),capsule=np.array([0]))
        with self.assertRaises(RuntimeError):
            sweep.levers(d)
