import math
import unittest
import json

import mujoco as mj
import numpy as np

from robot import depth, register, stand
from robot.ledger import ROOT


class DepthTest(unittest.TestCase):
    def test_units_and_basis(self):
        cam=depth.Camera((2.,1.,1.),(1.,1.,1.),5,5,5.)
        z=np.zeros((5,5),np.uint16)
        z[2,2]=1000
        np.testing.assert_allclose(cam.cloud(z),[[1.,1.,1.]])
        with self.assertRaises(ValueError):
            cam.cloud(z.astype(float))
        with self.assertRaises(register.Missing):
            register.tool(np.empty((0,3)),.032)

    def test_camera(self):
        for name,g,d,w in [('stick',.85,.032,.079),('swiffer',.97,.023,.060)]:
            scene=json.loads((ROOT/'scenes/stepstand.json').read_text())['common']
            _,m,v,*_=stand.build(dict(scene,rail=False,tool=name,grip=g))
            q=v.joint("floating").qpos
            q[:2]=[.828,-.011]
            q[3],q[6]=math.cos(.017),math.sin(.017)
            mj.mj_forward(m,v)
            cam=depth.Synthetic(register.FLOOR,19,blind=1)
            self.assertFalse(np.any(cam.read(m,v)))
            z=cam.read(m,v)
            self.assertEqual(z.dtype,np.uint16)
            estimate=register.tool(cam.cam.cloud(z),d,footprint=w)
            self.assertLess(math.hypot(estimate.x-.828,estimate.y+.011),.004)
            self.assertLess(abs(estimate.yaw-.034),.018)
            self.assertGreater(estimate.points,120)
