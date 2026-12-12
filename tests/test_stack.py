import unittest
import numpy as np

from robot.stack import objects,check_path,trajectory,touches,times
from robot.stack_measure import register
from scripts.stack_trials import setup,cases


class StackTests(unittest.TestCase):
    def test_starts_and_orientation(self):
        c=setup()
        s,x,n=objects(c)
        self.assertTrue(np.all(x[n:,0]<0))
        self.assertTrue(np.all(x[:n,0]>0))
        self.assertAlmostEqual(register(x,s,n)["center_mm"],190.)
        self.assertGreater(np.min(s.vertices[n:,2])-np.max(s.vertices[:n,2]),.9)
        x[n:,0]+=c["spacing"]
        x[n:,2]+=.003
        m=register(x,s,n)
        np.testing.assert_allclose([m[k] for k in ("iou","overlap","ordered","upper_area","lower_area")],1.)
        self.assertLess(m["raster"],1e-6)
        self.assertLess(m["center_mm"],1e-6)
        x[n:,2]-=.006
        m=register(x,s,n)
        self.assertEqual(m["ordered"],0.)
        self.assertEqual(m["iou"],1.)
        x[n:,0]+=.080
        m=register(x,s,n)
        self.assertAlmostEqual(m["overlap"],.5)
        self.assertAlmostEqual(m["iou"],1/3)

    def test_contact_channels(self):
        w=times()
        signal=np.zeros((14780,8))
        signal[:11320,4:]=.1
        signal[5690:5777,6]=0.
        m=touches(signal,.001,w)
        self.assertEqual(m["lower_force_N"],0.)
        self.assertEqual(m["end_force_N"],0.)
        self.assertEqual(m["hold_fraction"].min(),1.)
        self.assertAlmostEqual(m["longest_gap_ms"][1],87.)
        signal[:,0]=.6
        m=touches(signal,.001,w)
        self.assertEqual(m["lower_force_N"],.6)
        self.assertEqual(m["end_force_N"],.6)

    def test_reference(self):
        for item in cases():
            c=setup()|item
            q=trajectory(c,.005)
            m=check_path(c,q,.005)
            self.assertTrue(m["feasible"])
            self.assertGreater(m["hand_clearance_mm"],60.)
            self.assertAlmostEqual((q[-1,:,0]-q[0,:,0]).mean(),c["spacing"])
