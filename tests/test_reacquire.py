import unittest

import numpy as np

from robot import reacquire as r
from robot.sensor_link import HandFrame
from scripts.recovery_trials import pilot,rest


class Reacquire(unittest.TestCase):
    def test_cases(self):
        allcases=pilot()["cases"]+rest()["cases"]
        self.assertEqual(len(allcases),45)
        self.assertEqual(len(set((c["task"],c["pulse"],c["policy"],c["mode"]) for c in allcases)),45)

    def test_camera_motion_calibration(self):
        c=pilot()["cases"][-1]
        s=r.Session(c,{},None)
        _,_,im=r.home_view.camera_frame(c,s.m,s.v)
        np.testing.assert_array_equal(im,s.camera.observe(s.m,s.v))
        # Isolate the sensor transform on a second, independent model.
        test=r.Camera(c)
        s.v.qpos[0]+=.04
        r.mj.mj_forward(s.m,s.v)
        self.assertFalse(np.array_equal(im,test.observe(s.m,s.v)))
        np.testing.assert_allclose(test.sensor.origin,test.eye+[.04,0.,0.])

    def test_early_veto_and_retreat(self):
        c=pilot()["cases"][-1]
        s=r.Session(c,{},None)
        d=s.sense()
        plan,info=r.planning(c,d)
        self.assertTrue(info["executed"])
        guard=r.Guard(plan)
        self.assertGreater(guard.limit,.025)
        self.assertLess(guard.limit,.032)
        empty=HandFrame((2,0),(.012,.012,.040,.040))
        guard.read(guard.close-1,empty)
        self.assertIsNone(guard.warned)
        guard.read(guard.close,empty)
        self.assertEqual(guard.reason,"narrow")
        for t in np.linspace(0.,guard.close/200.,7):
            _,a,x,vel,_=plan.at(round(t,7))
            _,b,y,back,grip=r.reverse(plan,t)
            self.assertFalse(grip)
            self.assertEqual(x,y)
            self.assertEqual(vel,-back)
            np.testing.assert_array_equal(a,b)
        np.testing.assert_array_equal(r.reverse(plan,0.)[1],r.motion.stowed())

    def test_pair_signal(self):
        c=pilot()["cases"][0]
        p,_=r.planning(c,r.home_view.environment(c))
        for count,why in [(0,"contact"),(2,None)]:
            g=r.Guard(p)
            for i in range(g.close,g.take):
                g.read(i,HandFrame((count,count),(.017,.017,.017,.017)))
            self.assertEqual(g.reason,why)
            self.assertEqual(g.report()["observed_ms"],120)
