from unittest import TestCase

import numpy as np

from cx import skew


class VariableDelay(TestCase):
    def test_fractional_delays_cross_knots_and_stop(self):
        q = np.array([[0.,1.,0.],[1.,-1.,0.],[2.,1.,0.],[2.,0.,0.]])
        def at(t):
            return np.stack([np.interp(t,np.arange(len(q)),p) for p in q.T],axis=-1)
        for k in skew.K:
            d = skew.variation(q,k)
            self.assertEqual(d.shape,(len(q)-1+k,3))
            i = np.arange(len(d))[:,None,None]
            times = i+np.arange(9)[None,:,None]/8
            actual = at(times-np.linspace(0,k,33)[None,None,:])
            center = at(times-k//2)
            np.testing.assert_allclose(d,np.max(np.abs(actual-center),axis=(1,2)),rtol=0.,atol=1.e-14)

    def test_constant_path_loses_nothing(self):
        r = np.full((2,3),.012)
        for k in skew.K:
            a = skew.delayed(r,np.ones((3,2)),k,np.ones((3,2)))
            self.assertEqual(a.shape,(2+k,3))
            np.testing.assert_array_equal(a,np.full(a.shape,.012))

    def test_bound_covers_either_direction(self):
        q = np.array([[0.],[.001],[.0]])
        coeff = np.array([[1.],[0.]])
        gap = np.array([[.0085,.012],[.0105,.012]])
        x = skew.delayed(gap,q,1,coeff)
        np.testing.assert_allclose(x[:,0],[.0075,.0095,.0095])
        np.testing.assert_array_equal(x[:,1],[.012,.012,.012])
        with self.assertRaises(RuntimeError):
            skew.delayed(gap,q,1,-coeff)

    def test_discriminating_clip_witness(self):
        a = np.array([[.012]])
        b = np.nextafter(a,0.)
        ends = np.vstack([a,a])
        c = np.full((1,2),1.e-17)
        r = skew.witnesses(a,b,ends,ends,np.ones((1,1)),np.array([[0.],[1.e-15]]),
                           c,c,np.array([0]),np.array([1]))
        self.assertEqual(len(r),1)
        self.assertEqual(r[0]["geometry"],[0,1])
        self.assertGreater(r[0]["host_bound_m"],r[0]["device_bound_m"])
