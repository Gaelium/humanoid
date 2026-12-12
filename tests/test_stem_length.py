import unittest
import numpy as np

from robot import cycle,package
from robot.instruments import gravity
from robot.ledger import records,digest
from robot.rim_clearance import bounds,flags,Sweep
from scripts.stem_trials import cases


class GuideDistance(unittest.TestCase):
    def test_parallel_axis(self):
        # These centers induce face, corner, cap and edge minimizers.
        centers=np.array([[0.,.19,0.],[.14,.14,0.],[0.,0.,.053],[.14,.14,.07]])
        h=np.array([.02,.02,.03])
        for i,c in enumerate(centers):
            radial=max(0.,np.linalg.norm(np.maximum(abs(c[:2])-h[:2],0.))-.12)
            exact=np.hypot(radial,max(0.,abs(c[2])-.035))*1000
            b=bounds(c[None,:],[[0,0,1]],h,.12,.005)
            self.assertLessEqual(b["lower_mm"],exact,i)
            self.assertGreaterEqual(b["upper_mm"],exact,i)
            self.assertLess(b["uncertainty_um"],.01)
        b=bounds(centers,np.tile([0.,0.,1.],(4,1)),h,.12,.005)
        self.assertEqual(b["upper_index"],2)
        self.assertAlmostEqual(b["upper_mm"],18.,places=5)
        overlap=bounds([[0,0,0]],[[1,0,0]],h,.12,.005)
        self.assertEqual(flags(overlap,.002),["gap_margin"])
        self.assertEqual(flags(dict(b,lower_mm=1.),.002),["gap_uncertain"])
        self.assertEqual(flags(dict(b,uncertainty_um=11.),.002),["gap_precision"])
        with self.assertRaises(ValueError):
            bounds(centers,centers,h,.12,.005)

    def test_oblique_witness(self):
        # Analytic support in the separating direction produces two points
        # of known shortest distance, also when the cylinder face is tilted.
        rng=np.random.default_rng(37)
        half=np.array([.009,.075,.026])
        for _ in range(40):
            axis,n=rng.normal(size=(2,3))
            axis/=np.linalg.norm(axis)
            n/=np.linalg.norm(n)
            l=axis@n
            radial=n-axis*l
            radial/=np.linalg.norm(radial)
            d=rng.uniform(.0001,.020)
            center=half*np.sign(n)+.005*np.sign(l)*axis+.11*radial+d*n
            result=bounds(center[None,:],axis[None,:],half,.11,.005)
            self.assertLessEqual(result["lower_mm"],d*1000)
            self.assertGreaterEqual(result["upper_mm"],d*1000)
            self.assertTrue(np.all(abs(result["box_mm"])<=1000*half+1.e-9))
            offset=result["cylinder_mm"]*.001-center
            self.assertLessEqual(abs(axis@offset),.0050000001)
            self.assertLessEqual(np.linalg.norm(offset-axis*(axis@offset)),.1100000001)

    def test_stems(self):
        inputs=list(cases())
        self.assertEqual(len(inputs),36)
        masses=[]
        for i,c in enumerate(inputs[:3]):
            b,m,v,xml,*_=cycle.build(c)
            hand=b.d
            ext=.004*i
            stem=m.geom("blstem")
            self.assertAlmostEqual(stem.pos[0]-stem.size[0],package.FRONT)
            self.assertAlmostEqual(stem.pos[0]+stem.size[0]-(hand.offset-.029),.008)
            self.assertAlmostEqual(m.site("btcp").pos[0],.151+ext)
            self.assertAlmostEqual(m.geom("bguide").size[0],.009)
            sweep=Sweep(m,v,m.geom("ceramic").id,5)
            for j in range(3):
                sweep.record(.001*j)
            self.assertEqual(sweep.result()["samples"],3)
            masses.append(m.body_subtreemass[m.body("base").id])
            torque=gravity(hand,np.zeros(12))
            self.assertAlmostEqual(torque[4],-9.81*package.pitch_moment(ext))
            if i==0:
                for row in records(batch="loadedhand"):
                    if row["case"]==137 and row["outcome"]!="interrupted":
                        self.assertEqual(digest(xml.encode()),row["assets_sha256"])
        np.testing.assert_allclose(np.diff(masses),4*.044/6.,rtol=1.e-5)
