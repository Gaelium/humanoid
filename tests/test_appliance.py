import math
import unittest
import numpy as np
import mujoco as mj
from robot.appliance import build,door_point,knob,HINGE,SWING,latch


class Appliance(unittest.TestCase):
    def test_arc_and_passive_torque(self):
        c=dict(design="belt",task="doorclose",extension=True)
        b,m,v,*_=build(c)
        self.assertEqual(m.joint("panel").type[0],mj.mjtJoint.mjJNT_HINGE)
        self.assertEqual(m.joint("basket").type[0],mj.mjtJoint.mjJNT_SLIDE)
        for theta in np.linspace(0,SWING,5):
            v.joint("panel").qpos[0]=theta
            mj.mj_forward(m,v)
            np.testing.assert_allclose(v.body("shaft").xpos,door_point(theta,knob(c)),atol=1e-9)
            latch(v,16)
            self.assertAlmostEqual(v.joint("panel").qfrc_applied[0],-8.8 if theta==0 else 0)
        self.assertFalse(any(m.actuator_trnid[i,0] in (m.joint("panel").id,m.joint("basket").id) for i in range(m.nu)))

    def test_shelf_limit_not_moved_by_command(self):
        b,m,v,xml,path,end,release=build(dict(design="belt",task="rackout",extra=.003))
        self.assertAlmostEqual(path.at(release)[0][0],.513)
        self.assertAlmostEqual(end,.510)
        self.assertAlmostEqual(m.joint("basket").range[1],.510)
