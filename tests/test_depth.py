import math
import unittest
import json

import mujoco as mj
import numpy as np

from robot import depth, register, stand
from robot.ledger import ROOT


class DepthTest(unittest.TestCase):
    def test_plane_range_across_bindings(self):
        m=mj.MjModel.from_xml_string('<mujoco><worldbody><geom type="box" size=".1 2 2" pos="1.1 0 1"/></worldbody></mujoco>')
        v=mj.MjData(m)
        mj.mj_forward(m,v)
        camera=depth.Camera((0.,0.,1.),(1.,0.,1.),5,5,5.)
        sensor=depth.Synthetic(camera,19,drop=0,shift=0,rotation=0,noise=0)
        np.testing.assert_array_equal(sensor.read(m,v),np.full((5,5),1000,np.uint16))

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

    def test_floor_guard(self):
        from robot.run import expand
        cases=expand(json.loads((ROOT/"scenes/floorview.json").read_text()))
        for c in cases[::50]:
            _,m,v,*_=stand.build(c)
            cam=depth.Synthetic(register.FLOOR,c["seed"])
            points=cam.cam.cloud(cam.read(m,v))
            try:
                form,dz=register.transition(points)
                self.assertLess(abs(c["rise"]-dz),.001)
            except register.Missing:
                form="unknown"
            self.assertEqual(form,c["truth_profile"])
            self.assertEqual(register.permit("swiffer",form),c["expect_go"])
        row={}
        stand.solve(dict(cases[100],model="stand"),row)
        self.assertEqual(row["events"],["surface_abort"])
        self.assertEqual(row["metrics"]["travel_s"],0.)

    def test_paired_draw(self):
        from scripts.challenges import stroke
        from robot.run import expand
        for kind in ("level","bevel","stick"):
            g=expand(stroke(kind,2042,3))
            self.assertEqual(len(g),9)
            for i in range(3):
                twins=g[i::3]
                self.assertEqual([c.pop("mode") for c in twins],["M","E","A"])
                self.assertEqual(twins[0],twins[1])
                self.assertEqual(twins[1],twins[2])
