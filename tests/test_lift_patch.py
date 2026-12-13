import unittest
import numpy as np
from types import SimpleNamespace
from scripts import lift_trials,drum_transfer
from robot import lift_patch, fingers, spread, fold_path


class LiftMaterial(unittest.TestCase):
    def test_rigid_fit(self):
        a=np.array([[0.,0.,0.],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]])
        b=a@np.array([[0.,1.,0.],[-1.,0.,0.],[0.,0.,1.]])+[1,2,3]
        np.testing.assert_allclose(lift_patch.shape_error(a,b),0.,atol=1.e-12)
        self.assertGreater(lift_patch.shape_error(a,-a).max(),.1)

    def test_normal_tangent_and_pair(self):
        c=next(lift_trials.cases())
        # Two locked drums touching cloth near the bottom. Both hands translate.
        p=np.array([[-.011,.05,0.,0.,0.,0.,1.],[.011,.05,0.,0.,0.,0.,1.],
                    [-.011,-.05,0.,0.,0.,0.,1.],[.011,-.05,0.,0.,0.,0.,1.]])
        x=p[:,:3].copy()+[0.,0.,-.0105]
        score=SimpleNamespace(c=c,tips=fingers.tips(c)*2,patch=[[0,1],[2,3]])
        track=lift_patch.Track()
        for i in range(128):
            u=i/127.
            motion=np.array([.01,.05,.1])*u
            cloth=x+motion
            poses=p.copy()
            poses[:,:3]+=motion
            cloth[:2,1]+=.005*u
            cloth[2:,2]-=.006*u
            track.sample(score,2.08+.01*i,cloth,poses)
        metrics=dict(tracking_mm=[5.,6.])
        events=[]
        track.finish(metrics,events)
        self.assertFalse(events)
        a,b=metrics["lift_patch"]["hands"]
        np.testing.assert_allclose(a["trace"][-1],[5.,5.,0.,5.,5.,0.,2,2,5.],atol=1.e-9)
        np.testing.assert_allclose(b["trace"][-1][:8],[6.,6.,0.,6.,0.,6.,0,0],atol=1.e-9)
        self.assertIsNone(b["trace"][-1][8])
        with self.assertRaises(ValueError):
            lift_patch.Track().sample(score,2.09,x,p)

    def test_empty_and_changed_frame(self):
        c=next(lift_trials.cases())
        p=np.array([[-.011,.05,0.,0.,0.,0.,1.],[.011,.05,0.,0.,0.,0.,1.]])
        empty=lift_patch.Patch(np.array([[0.,1.,1.]]),p,fingers.tips(c),.0015)
        self.assertEqual(empty.result()["count"],0)
        a=lift_patch.Patch(p[:,:3]+[0.,0.,-.0105],p,fingers.tips(c),.0015)
        q=p.copy()
        q[0,0]-=.002
        q[1,0]+=.002
        a.add(p[:,:3]+[0.,0.,-.0105],q)
        self.assertAlmostEqual(a.trace[0][0],0.)
        self.assertAlmostEqual(a.trace[0][4],2.)

    def test_inputs(self):
        z=list(lift_trials.cases())
        self.assertEqual(len(z),16)
        for original,base,test in zip(drum_transfer.inputs(),z[:8],z[8:],strict=True):
            self.assertEqual(dict(original,lift_probe=True),base)
            self.assertEqual(dict(base,gripper="stepped",face_mu=.78,cutback=.014,strip_span=.064),test)
            self.assertEqual(fold_path.times(test),fold_path.times(base))
        self.assertTrue(spread.check(z[-1])["feasible"])
