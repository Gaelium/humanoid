import importlib
import math
import unittest

import mujoco as mj
import numpy as np

from robot.bridge import Sweep
from robot.package import fit,servos
from robot.run import expand
from scripts.pack_trial import packed


class PackageTests(unittest.TestCase):
    def test_servo_bays(self):
        self.assertEqual(len(list(servos())),7)
        self.assertGreaterEqual(min(fit().values()),1.)
        self.assertAlmostEqual(fit()['rollr-jaw'],1.1)
        with self.assertRaises(ValueError):
            list(servos(.0036))

    @staticmethod
    def model(c):
        b,m,v,*_=importlib.import_module("robot."+c["model"]).build(c)
        return b,m,v

    def test_reset(self):
        for shape in (False,True):
            for c in expand(packed(shape)):
                b,m,v=self.model(c)
                s=Sweep(b,m,v)
                self.assertEqual(len(s.result),44)
                self.assertGreater(s.observe(0.),.01)
                self.assertEqual(v.ncon,3) # wheel supports
                for tag in "ab":
                    self.assertEqual(m.body(tag+"wrist").parentid[0],m.body(tag+"pitching").id)
                    self.assertEqual(m.body(tag+"pitching").parentid[0],m.body(tag+"turret").id)

    def test_higher_shaft(self):
        from scripts.raise_palm import raised
        from robot.package import YAW_AXLE,HIGH
        self.assertAlmostEqual(math.hypot(YAW_AXLE,.036),.040)
        self.assertGreaterEqual(min(fit(True).values()),1.)
        for short in (False,True):
            c=raised(short)[1]
            b,m,v=self.model(c)
            self.assertEqual(b.bridge,HIGH)
            s=Sweep(b,m,v)
            self.assertIn("ayawcase-alpad",s.result)
            self.assertIn("bfore-brnose",s.result)
            self.assertEqual("bfore-blstrip" in s.result,short)
            self.assertGreater(s.observe(0.),.01)
            self.assertAlmostEqual(m.geom("ayawcase").pos[2],.176)

    def test_remote_pair(self):
        from scripts.yaw_remote import cases
        from robot.package import mast_gap
        self.assertLess(mast_gap(2.50995),0.)
        self.assertGreater(mast_gap(-2.39397),.005)
        self.assertGreaterEqual(min(fit(remote=True).values()),1.)
        c=cases()
        self.assertEqual(c[-2],dict(c[6],valve_pre=.271))
        self.assertEqual(c[-1],dict(c[16],valve_pre=.271))
        for d in (c[0],c[11],c[21]):
            b,m,v=self.model(d)
            self.assertTrue(b.remote)
            self.assertEqual(v.ncon,3)
            s=Sweep(b,m,v)
            self.assertIn("abeltcase-alpad",s.result)
            self.assertGreater(s.observe(0.),.01)
            self.assertAlmostEqual(m.geom("ayawcase").pos[0]-m.body("aturret").pos[0],-.255)
            self.assertAlmostEqual(m.geom("abeltcase").pos[0]-m.body("aturret").pos[0],-.120)

    def test_projected_gaps(self):
        b,m,v=self.model(expand(packed())[0])
        s=Sweep(b,m,v)
        def gap(pitch,roll):
            v.joint('apitch').qpos[0]=pitch
            v.joint('aroll').qpos[0]=roll
            mj.mj_forward(m,v)
            return s.observe(2.)
        self.assertGreater(gap(-.55,0.),.005)
        self.assertGreater(gap(.55,0.),.005)
        for angle in [-math.pi/2,0,math.pi/2]:
            self.assertGreater(gap(math.pi/2,angle),.005)
        self.assertLess(gap(-.55,math.pi/2),0.)
        self.assertGreater(gap(0.,0.),.005)
        self.assertLess(s.result["ayawcase-apalm"]["mm"],0.)
        self.assertEqual(s.result["ayawcase-apalm"]["t"],2.)
        self.assertTrue(np.isfinite([r["mm"] for r in s.result.values()]).all())
