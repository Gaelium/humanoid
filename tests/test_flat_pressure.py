import unittest
import numpy as np
from scipy.integrate import quad

from robot import flat_pressure as f
from robot.quadrature import surface
from robot.textile import rectangle


class FlatForce(unittest.TestCase):
    def test_2d_normal_force(self):
        for w in f.WIDTHS:
            for load in f.TARGETS:
                depth=f.depth(load,w)
                self.assertLess(depth,f.C)
                h=f.R+f.C-depth
                a=np.sqrt((f.R+f.C)**2-h*h)
                def vertical(x):
                    dist=np.hypot(x,h)
                    gap=dist-f.R
                    b=np.sqrt(max(0.,f.C**2-gap**2))
                    def pressure(y):
                        sep=np.hypot(gap,y)
                        return f.STIFF*(f.C-sep)*h*gap/(dist*sep)
                    center=w*pressure(0.)
                    return center+2.*quad(pressure,0.,b,epsabs=1.e-10)[0]
                predicted=quad(vertical,-a,a,epsabs=1.e-9,epsrel=1.e-10)[0]
                self.assertAlmostEqual(predicted,load,places=8)

    def test_local_stencils(self):
        s=rectangle([5,6],[.160,.140])
        for n in f.ORDERS:
            for name in ("orbit","centers"):
                ids,w,area=surface(s,n,name)
                self.assertTrue(w.min()>=0.)
                np.testing.assert_allclose(w.sum(axis=1),1.,atol=1.e-14)
                self.assertEqual(len(ids),20*f.per_cell(name,n))
                lump=np.bincount(ids.ravel(),(w*area[:,None]).ravel())
                np.testing.assert_allclose(lump,s.mass_fraction*s.area,rtol=1.e-12)
                if name=="orbit":
                    moments=np.einsum("pi,pj,p->ij",w,w,area)
                    np.testing.assert_allclose(moments,s.area*(np.eye(3)+1.)/12.,atol=1.e-14)
        with self.assertRaises(ValueError):
            surface(s,8,"orbit")

    def test_zero_slip(self):
        h=f.R+f.C-.0001
        p=np.array([-.0002,0.,.0002])
        y=np.array([-.0222,0.,.0222])
        a=np.array([1.,2.,1.])*1.e-5
        force,cop,n=f.contact(h,.044,p,y,a)
        self.assertEqual(n,3)
        np.testing.assert_allclose(force[:2],0.,atol=1.e-15)
        np.testing.assert_allclose(cop,0.,atol=1.e-15)
        self.assertGreater(force[2],0.)
        missed=f.contact(h,.044,p+.01,y,a)
        self.assertEqual(missed[2],0)
        self.assertFalse(missed[0].any())
