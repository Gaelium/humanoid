import unittest
from types import SimpleNamespace

import numpy as np

from scripts.rim_drift import trials,PICKS
from robot.cycle import build
from robot.rim_drift import Creep,usage,surface_velocity,tangent


class DriftTest(unittest.TestCase):
    def test_contact_motion(self):
        w=np.array([0.,1.,0.,.1,.2,.3])
        delta=surface_velocity(w,np.array([1.,0.,0.]),np.array([2.,0.,0.]))
        np.testing.assert_allclose(delta,[.1,.2,-.7])
        np.testing.assert_allclose(tangent(delta,np.array([0.,1.,0.])),[.1,0.,-.7])
        friction=np.array([.1,.1,.002,.0001,.0001])
        self.assertAlmostEqual(usage(np.array([10.,.6,0.,.016,0.,0.]),friction,4),1.)

    def test_clock_and_projection(self):
        c=list(trials())[2*len(PICKS)+8]
        b,m,v,*_=build(c)
        out={}
        patch=SimpleNamespace(article=m.geom("ceramic").id,ids={})
        drift=Creep(m,v,patch,c["carry_ratio"],out)
        drift.adjust(2.,1.,1.,3.)
        self.assertEqual(m.opt.impratio,8)
        drift.ready(np.array([0.,0.,.02]))
        drift.adjust(2.+b.dt,1.+b.dt,1.,3.)
        self.assertEqual(m.opt.impratio,4)
        drift.sample(2.005,.005,np.zeros(3),np.eye(3),np.array([0.,0.,.023]),np.array([.003,0.,.004]))
        self.assertAlmostEqual(out["creep"]["world_z_mm"],3.)
        self.assertAlmostEqual(out["creep"]["projected_z_mm"],1.)
        self.assertAlmostEqual(out["creep"]["peak_mm"],5.)
        self.assertEqual(out["creep"]["absent"],1)
        drift.adjust(4.,3.,1.,3.)
        self.assertEqual(m.opt.impratio,8)
        self.assertEqual(out["creep"]["end_s"],4.)

    def test_groups(self):
        z=list(trials())
        n=len(PICKS)
        self.assertEqual(len(z),n*5)
        for j,c in enumerate(z):
            self.assertEqual(c["wrist_case"],PICKS[j%n])
            self.assertEqual(c["carry_ratio"],[8,8,4,16,8][j//n])
            self.assertEqual(dict(c,dt=.00025,lip=.028,carry_ratio=8),z[j%n])
