import unittest
from types import SimpleNamespace

import numpy as np

from robot.fingers import fabric,Score
from robot.patch_audit import (Hold,cartesian,keys,unloaded_grid,excursion,
                               START,END,POINTS,SIDE)
from robot.quadrature import samples
from robot.textile import rectangle
from scripts.patch_trials import cases


class Tracking(unittest.TestCase):
    def test_interpolation(self):
        for shape,order in (((25,19),4),((49,37),2)):
            sheet=rectangle(shape,(.24,.18))
            ids,w=unloaded_grid(sheet,order)
            ids0=cartesian(sheet.vertices,ids,w)
            np.testing.assert_array_equal(keys(ids0),np.arange(POINTS))
            x=sheet.vertices.copy()
            x[:,2]=x[:,1]*.3
            moved=cartesian(x[None],ids,w)
            np.testing.assert_allclose(moved[0,:,2],.3*ids0[:,1],atol=1.e-12)
            with self.assertRaises(ValueError):
                keys(ids0+.0001)

    def test_percentile_does_not_commute(self):
        x=np.zeros((11,10,3))
        x[1:,np.arange(10),0]=np.eye(10)*.001
        z=excursion(np.arange(10),x)
        self.assertAlmostEqual(z["simultaneous_mm"],.1)
        self.assertAlmostEqual(z["individual_mm"],1.)
        self.assertTrue((z["sites"][:,1]==1000).all())
        self.assertIsNone(excursion([],x[:,:0])["peak_mm"])

    def test_top_sheet_and_frames(self):
        trials=list(cases())
        self.assertEqual(len(trials),12)
        for c in trials[3::4]:
            sheet,x,n=fabric(c)
            score=Score(c,sheet,x,n)
            h=Hold(score)
            ids,w,_=samples(sheet,c["order"])
            active=np.zeros((len(ids),2))
            active[ids[:,0]<n,0]=1
            center=(c["mesh"][0]//2)*c["mesh"][1]+c["mesh"][1]//2
            active[(ids[:,0]==n+center)&(w[:,0]==1),1]=1
            def wrapped(arr):
                return SimpleNamespace(numpy=lambda:arr)
            hand=SimpleNamespace(ids=wrapped(ids),weights=wrapped(w),follow=wrapped(active))
            pose=np.zeros((2,7))
            pose[:,6]=1.
            pose[:,2]=score.tips[0].half[2]+x[-1,2]
            for j in range(START,END+1):
                pos=pose.copy()
                pos[1,2]+=.002*(j-START)/(END-START)
                score.sample(j*.01,x,pos)
                h.capture(j,x,pos)
            z=h.finish(sheet,hand)
            self.assertGreater(z["legacy"]["count"],0)
            self.assertEqual(z["loaded"][0]["pad"]["count"],0)
            p=z["loaded"][1]
            self.assertEqual(p["pad"]["count"],1)
            self.assertEqual(p["pad"]["sites"].tolist(),[[48*SIDE+36,2000]])
            self.assertAlmostEqual(p["mid"]["peak_mm"],1.)
            self.assertAlmostEqual(z["separation_mm"],2.)

    def test_dense_loaded_sites(self):
        from robot.patch_audit import dense_sites
        from scripts.dense_trials import cases
        trials=list(cases())
        self.assertEqual(len(trials),10)
        for c in trials[-2:]:
            sheet,x,n=fabric(c)
            ids,w,a=samples(sheet,c["order"])
            weights=w.astype(np.float32)
            u=ids[:,0]>=n
            label,ix,t=dense_sites(sheet.vertices,ids,weights,n,u)
            self.assertEqual(len(label),289*217)
            np.testing.assert_array_equal(label,np.arange(len(label)))
            exact=np.array(np.unravel_index(label,(289,217))).T/1200.
            np.testing.assert_allclose(cartesian(sheet.vertices[-n:],ix,t)[:,:2],exact,atol=3.e-8)
            if c["order"]==6:
                continue
            def wrapped(arr):
                return SimpleNamespace(numpy=lambda:arr)
            score=Score(c,sheet,x,n)
            h=Hold(score)
            active=np.zeros((len(ids),2))
            active[np.flatnonzero(u)[::7000],1]=1.
            hand=SimpleNamespace(ids=wrapped(ids),weights=wrapped(weights),follow=wrapped(active),area=wrapped(a))
            pose=np.zeros((2,7))
            pose[:,6]=1.
            pose[:,2]=score.tips[0].half[2]+x[-1,2]
            for j in range(START,END+1):
                score.sample(j*.01,x,pose)
                h.capture(j,x,pose)
            d=h.finish(sheet,hand)
            self.assertEqual(d["loaded"][0]["pad"]["count"],0)
            self.assertEqual(d["loaded"][1]["pad"]["count"],9)
            self.assertAlmostEqual(d["spacing_mm"],5./6.)
            self.assertGreater(d["tag_min_Pa"],0.)
