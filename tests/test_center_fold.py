import unittest
import numpy as np

from robot import crease,fold_score,fold_path
from robot.fingers import fabric
from scripts import center_fold,two_drives


class CenterFold(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases=list(center_fold.cases())

    def test_motion(self):
        times=np.array([0.,1.6,3.35,5.4,5.8,6.8,8.3,9.8,10.2,13.38])
        self.assertEqual(len(self.cases),12)
        prior=list(two_drives.cases())
        for c in self.cases:
            q=crease.reference(c,times)
            old=fold_path.request(prior[c["two_case"]],times[:3])
            # Preserve grip timing while moving its location.
            np.testing.assert_allclose(q[:2,:,0],old[:2,:,0]+.119,atol=1.e-10)
            np.testing.assert_allclose(q[2,:,0],old[2,:,0]+.119-.056,atol=1.e-10)
            np.testing.assert_allclose(abs(q[:,:,1]),.104)
            np.testing.assert_allclose(q[:3,:,2:],old[:,:,2:])
            center=q[:,:,:3].mean(axis=1)
            np.testing.assert_allclose(center[[0,2,3,4,5,7,8,9],0],[0.]*5+[.108]*3,atol=1.e-10)
            np.testing.assert_allclose(center[[2,3,4,5,7,9],2]-.032,[.068,.14,.14,.108,.014,.117])
            self.assertAlmostEqual(center[6,0],.054 if c["crease"]=="line" else .108/np.sqrt(2))
            self.assertAlmostEqual(center[6,2]-.032,.061 if c["crease"]=="line" else .014+.094/np.sqrt(2))
            self.assertAlmostEqual(q[-1,1,0]-q[-1,0,0],.064)
            self.assertAlmostEqual(fold_path.times(c)["duration"],13.38)
        with self.assertRaises(ValueError):
            crease.reference(dict(self.cases[0],travel=4.),times)

    def test_reach(self):
        for c in self.cases[::3]:
            m=crease.check(c)
            self.assertTrue(m["feasible"])
            self.assertGreater(m["hand_clearance_mm"],100.)

    def test_orientation_and_flags(self):
        c=self.cases[0]
        _,x0,_=fabric(c)
        x=x0.copy()
        x[:,0]=.12-abs(x0[:,0])
        x[x0[:,0]<0.,2]+=.003
        m=crease.inverted(x,x0,c["mesh"])
        m.update(fold_score.placement(x,x0,c["mesh"]),pause_min_mm=6.)
        self.assertAlmostEqual(m["reflected_mm"],0.)
        self.assertGreater(m["stationary_mm"],45.)
        self.assertAlmostEqual(m["above_clear"],1.)
        self.assertAlmostEqual(m["fold_mm"],0.)
        actual=["anchor","jaw_speed"]
        self.assertEqual(crease.alternative(m,actual),["jaw_speed"])
        self.assertEqual(actual,["anchor","jaw_speed"])
        self.assertEqual(crease.alternative(m,["anchor"]),[])
        x[x0[:,0]<0.,2]-=.006
        m.update(crease.inverted(x,x0,c["mesh"]))
        self.assertEqual(crease.alternative(m,["anchor"]),["order_gap"])

    def test_full_clearance(self):
        c=self.cases[0]
        sheet,x0,_=fabric(c)
        s=crease.Crease(c,sheet,x0)
        x=x0.copy()
        t=np.arange(540,581)/100.
        for now,p in zip(t,crease.reference(c,t),strict=True):
            x[:,2]=.010
            if now==5.5:
                x[-1,2]=.002
            p=np.column_stack((p[:,:3],np.tile([0.,0.,0.,1.],(4,1))))
            s.observe(now,x,p,None)
        self.assertEqual(len(s.pause),41)
        self.assertAlmostEqual(min(s.pause),.5)
        self.assertEqual(s.first,[None,None])
        x[:33,2]=.0015
        s.observe(6.,x,p,None)
        self.assertEqual(s.first,[6.,None])
