"""Small offline fixtures for the mounted pair. No scene labels or hardware."""
from dataclasses import replace
from types import SimpleNamespace
import unittest

import numpy as np

from cxreal.stereo import Pair,material


def eye():
    return SimpleNamespace(width=512,height=384,f=375.,eye=(.002,-.235,1.475),axes=np.eye(3))


class MountedStereo(unittest.TestCase):
    def setUp(self):
        self.camera = eye()
        self.p = Pair.mounted(self.camera)

    def test_metric_baseline_and_optical_direction(self):
        p = self.p
        a = np.array([[375.,0.,255.5,0.],[0.,375.,191.5,0.],[0.,0.,1.,0.]])
        b = a.copy()
        b[0,3] = -23.625
        self.assertEqual(Pair.rectified(512,384,a,b,.28,3.),p)
        left,right = p.centers(self.camera)
        np.testing.assert_allclose(right-left,[.063,0.,0.],rtol=0,atol=1.e-14)
        np.testing.assert_allclose((right+left)*.5,self.camera.eye,rtol=0,atol=1.e-14)
        self.camera.axes = np.array([[0.,1.,0.],[-1.,0.,0.],[0.,0.,1.]])
        left,right = p.centers(self.camera)
        np.testing.assert_allclose(right-left,[0.,.063,0.],rtol=0,atol=1.e-14)
        self.camera.axes[2] *= -1.
        with self.assertRaises(ValueError):
            p.centers(self.camera)
        for col,delta in ((0,.5),(2,-1.),(3,23.625),(3,-23601.375),(3,47.25)):
            broken = b.copy()
            broken[0,col] += delta
            with self.assertRaises(ValueError):
                Pair.rectified(512,384,a,broken,.28,3.)

    def test_left_depth_reprojects_to_center_and_keeps_nearest(self):
        p = self.p
        d = np.full((384,512),np.nan)
        d[200,222] = 20.
        d[200,232] = 40.
        d[201,:5] = (0.,-1.,np.inf,7.,90.)
        d[202,0] = 20.
        z = p.depth(d)
        self.assertEqual(np.isfinite(z).sum(),3)
        self.assertAlmostEqual(z[200,222],1.18125)
        observed = p.project(z,self.camera)
        self.assertEqual(observed.dtype,np.uint16)
        self.assertEqual(observed[200,212],591)
        self.assertEqual(np.count_nonzero(observed),1)
        change = replace(p,cx=249.5,cy=194.5)
        self.assertEqual(change.project(z,self.camera)[197,218],591)
        self.assertFalse(p.project(np.full_like(z,np.nan),self.camera).any())

    def test_uses_all_four_quadrants_and_refuses_vertical_bias(self):
        pts = np.array([(x,y) for x in (90.,164.,320.,450.) for y in (70.,156.,265.)])
        rhs = pts-[20.,0.]
        self.assertEqual(self.p.landmarks(pts,rhs)["min_signed_px"],20.)
        for q in (rhs+[0.,.51],rhs+[21.,0.],rhs+[-90.,0.],rhs[:-1]):
            with self.assertRaises(ValueError):
                self.p.landmarks(pts,q)
        with self.assertRaises(ValueError):
            self.p.landmarks(pts/2.,rhs/2.)

    def test_missing_and_edge_accounting(self):
        valid = np.ones((2,3),bool)
        edge = np.array([[True,True,True],[False,False,False]])
        truth = np.ones((2,3))
        truth[0,2] = np.nan
        got = np.array([[1.01,np.nan,1.02],[.995,0.,-.1]])
        stats = material(got,truth,valid,edge)
        self.assertEqual([stats[k] for k in ("mask","valid","compared","edge")],[6,3,2,1])
        self.assertEqual(stats["missing_pct"],50.)
        self.assertAlmostEqual(stats["edge_mae_mm"],10.)
        self.assertAlmostEqual(stats["bias_mm"],2.5)
        self.assertAlmostEqual(stats["median_mm"],7.5)
        none = material(np.zeros_like(got),truth,valid,edge)
        self.assertEqual(none["missing_pct"],100.)
        self.assertIsNone(none["edge_mae_mm"])
        self.assertIsNone(none["p95_mm"])
        with self.assertRaises(ValueError):
            material(got,truth,~edge,edge)

    def test_integer_plane_and_mask_holes(self):
        p = self.p
        self.assertEqual(p.interval(),(5,96))
        with self.assertRaises(ValueError):
            replace(p,near_m=.08).interval()
        with self.assertRaises(ValueError):
            replace(p,width=100).interval()
        image = np.random.default_rng(523).integers(0,256,(384,512,3),dtype=np.uint8)
        right = np.zeros_like(image)
        right[:,:-20,:] = image[:,20:,:]
        left_mask = np.ones(image.shape[:2],bool)
        right_mask = left_mask.copy()
        left_mask[100:125,210:232] = False
        right_mask[160:175,245:273] = False
        z,stats = p.match(image,right,valid=(left_mask,right_mask))
        self.assertTrue(np.isnan(z[100:125,210:232]).all())
        self.assertTrue(np.isnan(z[163:171,269:288]).all())
        self.assertGreater(stats["missing"],0)
        self.assertEqual(stats["pixels"],512*384)
        patch = z[200:360,120:485]
        self.assertGreaterEqual(np.isfinite(patch).mean(),.95)
        self.assertLessEqual(np.nanmedian(abs(23.625/patch-20.)),.25)

    def test_identity_brown_rectification(self):
        grid = np.random.default_rng(74).integers(0,256,(384,512),dtype=np.uint8)
        intrin = np.array([[375.,0.,255.5],[0.,375.,191.5],[0.,0.,1.]])
        mapped,ok = self.p.rectify(grid,intrin,np.zeros(5),np.eye(3),"brown")
        np.testing.assert_array_equal(grid,mapped)
        self.assertTrue(ok[1:-1,1:-1].all())
        with self.assertRaises(ValueError):
            self.p.rectify(grid,intrin,np.zeros(4),np.eye(3),"unspecified")
        with self.assertRaises(ValueError):
            self.p.rectify(grid,intrin,np.zeros(4),-np.eye(3),"fisheye")
