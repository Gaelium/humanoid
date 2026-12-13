import unittest
import json

import numpy as np

from robot import garment,garment_path
from robot.ledger import ROOT
from robot.run import expand
from scripts import garment_trials


class Garment(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.first=expand(json.loads((ROOT/"scenes/garmentlift.json").read_text()))
        cls.slow=expand(json.loads((ROOT/"scenes/garmentslow.json").read_text()))

    def test_registration(self):
        self.assertEqual(list(garment_trials.cases()),self.first)
        self.assertEqual(len(self.first),16)
        for a,b in zip(self.first,self.slow,strict=True):
            self.assertEqual(dict(a,travel=2.),b)
        for a,b in zip(self.first[::2],self.slow[::2],strict=True):
            z=garment_path.check(a)
            self.assertFalse(z["feasible"])
            self.assertGreater(z["down_m_s"],.155)
            v=garment_path.check(b)
            self.assertTrue(v["feasible"])
            self.assertLess(v["down_m_s"],.109)
            self.assertGreaterEqual(v["housing_gap_mm"],11.999)

    def test_plan_rejection_preserves_shape(self):
        c=self.first[0]
        r={}
        garment.solve(c,r)
        self.assertEqual(r["cause"],"planning")
        self.assertEqual(r["events"],["reference"])
        self.assertNotIn("performance",r)
        a,b=map(garment.build,self.slow[:2])
        self.assertEqual(a.geometry()[:4],b.geometry()[:4])
        self.assertNotEqual(a.geometry()[4],b.geometry()[4])
        np.testing.assert_array_equal(a.x,b.x)
        with self.assertRaises(ValueError):
            garment.build(dict(c,speed_gate=False))
        with self.assertRaises(ValueError):
            garment_path.check(dict(c,feed=.01))

    def test_contact_classification(self):
        c=dict(self.slow[0],dt=.001)
        w=garment.fold_path.times(c)
        f=np.zeros((round(1000*w["duration"]),8))
        f[3000:6000,4:]=.06
        stats,events=garment.contact(f,c)
        self.assertEqual(events,[])
        self.assertEqual(stats["under_dwell_N"],0.)
        f[3123,0]=.05
        self.assertEqual(garment.contact(f,dict(c,sewn=False))[1],["lower_bite"])
        self.assertFalse(garment.contact(f,c)[1])
        f[3900:3961,6]=0.
        self.assertIn("lost_fold",garment.contact(f,c)[1])
        f[3900:3961,2]=.06
        self.assertFalse(garment.contact(f,c)[1])
        self.assertIn("lost_fold",garment.contact(f,dict(c,sewn=False))[1])
        f[-1,0]=.002
        self.assertIn("retained",garment.contact(f,dict(c,sewn=False))[1])
        with self.assertRaises(ValueError):
            garment.observed_signals(f[:,:4],False)

    def test_two_crests_are_distinct(self):
        c=self.slow[0]
        setup=garment.build(c)
        score=garment.Score(setup)
        x=setup.x.copy()
        x[score.n:,2]+=.061
        pose=np.zeros((4,7))
        pose[:,6]=1.
        pose[:,2]=.19
        for j in range(305,336):
            score.observe(j*.01,x,pose,setup)
        crest,mass,lead,free,join,whole=score.dwell[0]
        np.testing.assert_allclose(crest,[[0.,0.],[.061,.061]])
        np.testing.assert_allclose(mass,[0.,1.])
        np.testing.assert_allclose(free,[[0.,0.],[1.,1.]])
        self.assertLess(whole,.001)
