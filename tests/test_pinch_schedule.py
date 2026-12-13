import unittest
import numpy as np
from robot.fingers import Timing,tips,trajectory,fabric,Score,schedule
from scripts.shaft_delay import reference,cases


class PinchClock(unittest.TestCase):
    def setUp(self):
        self.rows=[dict(reference(),**x) for x in list(cases())[:3]]

    def test_clock_and_phase(self):
        t=np.array([1.87,2.08,3.05,3.35,3.42])
        base=trajectory(self.rows[0],tips(self.rows[0]),t)
        for c in self.rows:
            delay=Timing.plan(c)
            q=trajectory(c,tips(c),t+delay.carry)
            np.testing.assert_allclose(q,base,atol=1.e-11)
        c=self.rows[2]
        q,v=schedule(c)
        i=round((3.42+1.4)/c["dt"])
        self.assertLess(abs(v[:i,:,0]).max(),.015)
        self.assertLess(abs(v[i:,:,0]).max(),.021)
        self.assertEqual(len(q),round(7.65/c["dt"])+1)
        with self.assertRaises(ValueError):
            schedule(dict(c,duration=5.6))

    def test_vacant_nip_still_fails(self):
        c=dict(self.rows[1],dt=.001)
        cloth,x,n=fabric(c)
        score=Score(c,cloth,x,n)
        q,_=schedule(c)
        for i in range(10,len(q),10):
            pose=np.tile([0.,0.,0.,0.,0.,0.,1.],(2,1))
            pose[:,:3]=q[i,:,:3]
            score.sample(i*.001,x.copy(),pose)
        out,flags={"end_speed95_m_s":0.},[]
        score.result(np.zeros((len(q)-1,2)),np.zeros(11),out,flags)
        self.assertAlmostEqual(out["at_lift"]["time_s"],3.27)
        self.assertEqual(len(score.window),31)
        self.assertEqual(out["at_lift"]["both_fraction"],0.)
        self.assertIn("lift",flags)
        self.assertIn("contact",flags)
