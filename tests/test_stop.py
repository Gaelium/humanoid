import unittest
from robot.stop import ramp,solve


class Loss(unittest.TestCase):
    def test_profile(self):
        self.assertEqual(ramp(0),(0.,0.))
        self.assertEqual(ramp(.8),(1.,.4))
        self.assertAlmostEqual(ramp(1.6)[1],1.2)

    def test_brake_response(self):
        c = dict(design="belt",task="hardstop",brake=120,firm=True,
                 wrist=2.2,swing=True,load=.60,speed=.18,descent=.12)
        coast,secured = {},{}
        solve(dict(c,wheel=0),coast)
        solve(dict(c,wheel=2.2),secured)
        self.assertGreater(coast["metrics"]["travel_mm"],200)
        self.assertLess(secured["metrics"]["travel_mm"],35)
        self.assertIn("runout",coast["events"])
        self.assertEqual(secured["outcome"],"pass",secured)

    def test_only_wheel_floor_contacts_count_as_support(self):
        import mujoco as mj
        import numpy as np
        from robot.machine import Build,DESIGNS,Servo
        from robot.monitor import Monitor
        b=Build(DESIGNS["belt"])
        b.base([(-1,[.45,-.18,.72,0,0,0])],.05)
        m,v,xml=b.create()
        mon=Monitor(b,m,v,Servo(b,m,v))
        mj.mj_step(m,v,nstep=750)
        def old():
            return np.array([v.body(n).cfrc_ext[5] for n in ["left","right","base"]])
        np.testing.assert_allclose(mon.support_loads(),old(),atol=1e-6)
        self.assertAlmostEqual(sum(mon.support_loads()),sum(m.body_mass)*9.81,delta=1.)
        v.body("base").xfrc_applied[2]=25.
        mj.mj_step(m,v,nstep=100)
        self.assertAlmostEqual(old()[2]-mon.support_loads()[2],25.,places=6)
