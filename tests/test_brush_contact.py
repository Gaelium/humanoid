import unittest
from types import SimpleNamespace

import numpy as np

from robot.brush_contact import nearest_segment,reference,oriented,radial


class BrushDirection(unittest.TestCase):
    def test_single_tight_only_changes_manifold(self):
        from robot import witness
        b=SimpleNamespace(flags="")
        witness.configure(b,"single_tight")
        self.assertEqual(b.flags,'<flag multiccd="disable"/>')
        xml='<option timestep="0.00025"/>'
        self.assertEqual(witness.options(xml,"single_tight"),witness.options(xml,"tight"))
        self.assertIn('ccd_tolerance="1e-9"',witness.options(xml,"single_tight"))

    def test_interior_and_cap(self):
        p=np.array([.016,0.,.017995])
        axis=np.array([1.,0.,0.])
        d,n=reference(p,axis,.123,.013,.110,.005)
        np.testing.assert_allclose(n,[0.,0.,-1.])
        self.assertAlmostEqual(d,-.000005)
        x,v=nearest_segment(np.array([.02,.122,0.]),axis,.12,.11,.005)
        np.testing.assert_allclose(x,[0.,.122,0.],atol=1.e-12)
        np.testing.assert_allclose(v,[0.,-.012,0.],atol=1.e-12)

    def test_ends_and_corner(self):
        axis=np.array([0.,0.,1.])
        for sign in (-1.,1.):
            p=np.array([.119,0.,.117*sign])
            d,n=reference(p,axis,.10,.013,.11,.005)
            np.testing.assert_allclose(n,[-.6,0.,-.8*sign],atol=1.e-12)
            self.assertAlmostEqual(d,.002)
        with self.assertRaises(ValueError):
            reference(np.zeros(3),axis,.10,.013,.11,.005)

    def test_opposite_contact_order(self):
        point=np.array([0.,.013,.016])
        normal=np.array([0.,1.,0.])
        for pair in ((3,7),(7,3)):
            z=SimpleNamespace(geom=pair,frame=normal if pair[0]==3 else -normal)
            n=oriented(z,3)
            out=radial(point,np.zeros(3),np.array([0.,0.,1.]),.12)
            self.assertAlmostEqual(n@out,1.)
            z.frame*=-1.
            self.assertAlmostEqual(oriented(z,3)@out,-1.)
            z.frame*=-1.
