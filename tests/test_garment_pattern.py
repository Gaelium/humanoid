"""Geometry, conservation and constitutive screens for unrestrained garment joins."""
import unittest
import numpy as np

from robot import garment_pattern as shapes
from robot.constitutive import energy


class Patterns(unittest.TestCase):
    def test_openings_and_refinement(self):
        for item,area,seam,opened in (("tee",.0898,.90,4),("pants",.1016,1.36,3)):
            ref=None
            hashes=set()
            for h,diag in ((10,"alternate"),(10,"shifted"),(5,"alternate"),(5,"shifted")):
                p=shapes.cut(item,h,diag)
                self.assertAlmostEqual(p.panel.area,area)
                self.assertAlmostEqual(p.seam[1].sum(),seam)
                if ref is None:
                    ref=p.lengths()
                np.testing.assert_allclose(list(p.lengths().values()),list(ref.values()),atol=1.e-12)
                self.assertEqual(p.assembly(True),(1,opened))
                self.assertEqual(p.assembly(False),(2,2))
                self.assertEqual(len(set(p.seam[0])),len(p.seam[1]))
                hashes.add(p.identity())
            self.assertEqual(len(hashes),4)

    def test_actual_edges(self):
        p=shapes.cut("tee",10)
        self.assertAlmostEqual(p.lengths()["neck"],.16)
        self.assertAlmostEqual(p.lengths()["sleeve_left"],.10)
        self.assertAlmostEqual(p.lengths()["hem"],.24)
        self.assertAlmostEqual(p.lengths()["join_underarm"],.16)
        self.assertEqual(len(set(p.rim("neck"))&set(p.seam[0])),2)
        x=shapes.cut("pants",10)
        self.assertAlmostEqual(x.lengths()["waist"],.28)
        self.assertAlmostEqual(x.lengths()["ankle_right"],.12)
        self.assertAlmostEqual(x.lengths()["join_inseam"],.56)
        self.assertEqual(len(set(x.rim("ankle_left"))&set(x.seam[0])),2)

    def test_double_sheet_at_rest(self):
        for item in shapes.CUTS:
            p=shapes.cut(item,10)
            sheet,x=p.panels(.0015)
            self.assertAlmostEqual(sheet.area,2*p.panel.area)
            self.assertAlmostEqual(sheet.mass_fraction[p.n:].sum(),.5)
            np.testing.assert_allclose(sheet.strain(x),0.,atol=1.e-13)
            np.testing.assert_allclose(energy(sheet,x,dict(modulus=1800.,bend=4.e-5)),0.,atol=1.e-15)
            edges,k=shapes.links(p,80000.)
            unit=x[edges[:,1]]-x[edges[:,0]]
            force,U=shapes.law(unit,np.zeros_like(unit),k,.003,.00004)
            np.testing.assert_allclose(force,0.,atol=1.e-11)
            self.assertAlmostEqual(U,0.)
            self.assertTrue(np.all(edges[:,1]-edges[:,0]==p.n))

    def test_unilateral_forces_and_dissipation(self):
        rng=np.random.default_rng(42)
        n=120
        k=rng.uniform(100.,800.,n)
        direction=rng.normal(size=(n,3))
        direction/=np.linalg.norm(direction,axis=1)[:,None]
        d=direction*rng.uniform(.0031,.0045,(n,1))
        v=rng.normal(size=(n,3))
        f,U=shapes.law(d,v,k,.003,0.)
        damp,W=shapes.law(d,v,k,.003,.00004)
        self.assertEqual(U,W)
        np.testing.assert_array_less(0.,(f*d).sum(axis=1))
        self.assertTrue(np.all(((damp-f)*v).sum(axis=1)>=-1.e-12))
        np.testing.assert_allclose(np.cross(d,damp),0.,atol=1.e-13)
        slack,u=shapes.law(.5*d,v,k,.003,.00004)
        np.testing.assert_array_equal(slack,0.)
        self.assertEqual(u,0.)
        h=1.e-8
        delta=[shapes.law(d+sign*h*v,v,k,.003,0.)[1] for sign in (-1,1)]
        self.assertAlmostEqual((delta[1]-delta[0])/(2*h),np.sum(f*v),places=7)

    def test_scale_and_discretization(self):
        self.assertAlmostEqual(shapes.cut("tee",10,scale=2.).panel.area,4*.0898)
        self.assertAlmostEqual(shapes.cut("pants",5,scale=1.5).panel.area,2.25*.1016)
        with self.assertRaises(ValueError):
            shapes.cut("tee",10,scale=1.5)
        with self.assertRaises(ValueError):
            shapes.cut("pants",20)
        with self.assertRaises(ValueError):
            shapes.cut("towel",5)
