"""F24 registration, reach, timing and fold score checks without an accelerator."""
import unittest
import numpy as np

from robot.fold_score import placement,touch_stats,longest_miss
from robot.fold_path import times,request,check
from robot.fingers import tips
from robot.textile import rectangle
from scripts.fold_bare import motions,fold_settings


class FoldCheck(unittest.TestCase):
    def test_duration_reach_and_opening(self):
        for row in motions():
            c=dict(fold_settings(),**row)
            w=times(c)
            t=np.arange(0,w["duration"],.005)
            q=request(c,t)
            contact=tips(c)[0].support[0]
            opening=(q[:,1::2,0]-q[:,::2,0])-2*contact
            np.testing.assert_allclose(opening[0],.036)
            np.testing.assert_allclose(opening[-1],.048)
            self.assertGreater(opening.min(),0.)
            self.assertLess(np.max(np.abs(np.diff(opening,axis=0)))/.010,.04)
            self.assertTrue(check(c)["feasible"])
            self.assertGreater(q[-1,:,2].min()-tips(c)[0].support[2],.12)
            self.assertAlmostEqual((q[0,0,0]+q[0,1,0])*.5,-.5*c['size'][0]+c['inset'])
        self.assertFalse(check(dict(c,travel=1.2))["feasible"])

    def test_contact_cannot_be_averaged_away(self):
        c=dict(fold_settings(),**motions()[0])
        c["dt"]=.001
        a=np.ones((10980,4))
        a[7600:]=0.
        m,events=touch_stats(a,c)
        self.assertEqual(events,[])
        a[4100:4160,3]=0.
        m,events=touch_stats(a,c)
        self.assertIn("lost_fold",events)
        self.assertEqual(m["longest_gap_ms"][1],60)
        self.assertEqual(longest_miss(np.zeros(23,dtype=bool)),23)
        self.assertEqual(longest_miss(np.ones(23,dtype=bool)),0)

    def test_order_and_stationarity(self):
        s=rectangle((11,5),(.1,.05))
        x=s.vertices
        a=placement(x,x,(11,5))
        self.assertEqual(a["across"],0.)
        q=x.copy()
        q[:25,0]=.1-q[:25,0]
        q[:25,2]+=.003
        b=placement(q,x,(11,5))
        self.assertAlmostEqual(b["fold_mm"],0.)
        self.assertEqual(b["above"],1.)
        self.assertEqual(b["stationary_mm"],0.)
        q[:25,2]-=.006
        self.assertEqual(placement(q,x,(11,5))["above"],0.)
        q[:,0]+=.05
        self.assertAlmostEqual(placement(q,x,(11,5))["stationary_mm"],50.)

    def test_infeed_only_changes_the_transport(self):
        from scripts.fold_feed import motions
        for case in motions():
            c=fold_settings()|case
            w=times(c)
            q=request(c,[0.,1.87,3.05,w["start"],w["down"],w["retreat"]])
            x=q[:,:2,0].mean(axis=1)
            a=-.119
            b=a+c.get("feed",0.)
            d=.120+c.get("exit_offset",0.)
            np.testing.assert_allclose(x,[a,a,b,b,d,d])
            self.assertAlmostEqual(q[-1,1,0]-q[-1,0,0]-2*tips(c)[0].support[0],c.get("release_gap",.048))
            self.assertTrue(check(c)["feasible"])

    def test_deposit_and_partial_withdrawal(self):
        from scripts.controlled_fold import cases
        designs=list(cases())
        self.assertEqual(len(designs),22)
        for row in designs[:11]:
            c=fold_settings()|row
            w=times(c)
            q=request(c,[1.87,3.05,w["down"],w["retreat"]])
            center=q[:,:2,0].mean(axis=1)
            self.assertAlmostEqual(center[-1]-center[-2],c["release_shift"])
            self.assertAlmostEqual(q[-1,0,2]-tips(c)[0].support[2]-.003,c["release_height"])
            self.assertTrue(check(c)["feasible"])
