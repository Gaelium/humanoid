"""Independent checks on the F39c–e static screens."""
from unittest import TestCase
import numpy as np

from robot import jaw_guide as g,tooth as t
from scripts.gear_refine import trials


class GuideTests(TestCase):
    def test_support_converges_from_below(self):
        guide=g.DATA["MGN9H"]
        for step in (True,False):
            _,n,u,v=g.components(guide,step)
            a=np.arange(720)*np.pi/360
            sampled=n[:,None,:]+g.NORMAL*.85*(np.cos(a)[:,None]*u[:,None,:]+np.sin(a)[:,None]*v[:,None,:])
            peak=np.max(np.sum(np.abs(sampled/guide.scale),axis=2))
            analytic=g.worst(guide,step,.85)
            self.assertAlmostEqual(np.linalg.norm(analytic["tangent_N"]),30.6)
            self.assertTrue(peak<=analytic["use"]+1.e-10<peak+1.e-5)

    def test_long_carriage_fits_at_end_stops(self):
        p=g.DATA["MGN9H"].package()
        self.assertAlmostEqual(p["end_mm"],2.55)
        self.assertAlmostEqual(p["web_mm"],4.6)
        self.assertAlmostEqual(p["combined_g"],128.)
        self.assertTrue(all(x.package()["web_mm"]<11. for x in g.DATA.values()))

    def test_phase_certificate(self):
        c=trials()[1]
        base=t.check(dict(c,refine=1))
        self.assertLess(base["min_um"],0.)
        self.assertGreater(base["sample_min_um"],0.)
        for fraction in (.125,.5,.875):
            for sign in (-1.,1.):
                err=sign*c["error_mm"]
                sample,root=t.clearance(c["play_mm"],c["segments"],err,-err,fraction)
                self.assertGreater(root,0.)
                self.assertGreater(sample.min()*1000,base["min_um"])
                self.assertLess(sample.max()*1000,base["max_um"])
        self.assertGreater(base["combined_um"],45.)

    def test_alternating_racks_and_repeated_tooth(self):
        w=t.pinion(.1,48)
        n=len(w)//t.N
        self.assertTrue(np.all(np.linalg.norm(np.diff(w,axis=0),axis=1)>1.e-6))
        np.testing.assert_allclose(np.roll(w,-n,axis=0),t.rotate(w,2*np.pi/t.N),atol=1.e-12)
        for side in (-1,1):
            z=t.rack(.1,side)[:,1]*side
            self.assertEqual(z.max(),-9.)
            self.assertEqual(z.min(),-21.2)
        self.assertGreater(min(t.end_clearance(.10)),0.)
