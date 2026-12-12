import unittest
import zlib

import mujoco as mj
import numpy as np

from robot.machine import Servo
from robot.monitor import Monitor
from robot.counter import Area,Pressure,build,pattern


class Counter(unittest.TestCase):
    def setUp(self):
        self.case = dict(seed=0,feedback=True,drag=.25,design="belt")

    def test_no_force_or_no_motion(self):
        area = Area(.61)
        pos = np.array([.55,.12])
        area.add(pos,np.eye(3),np.ones(9),0.)
        area.add(pos,np.eye(3),np.ones(9)*.15,.2)
        self.assertEqual(area.result()["area"],0)
        area.add(pos,np.eye(3),np.ones(9),.02)
        r = area.result()
        bits = np.frombuffer(zlib.decompress(bytes.fromhex(r["map_bits"])),np.uint8)
        occupied = np.unpackbits(bits)[:area.travel.size].reshape(r["map_shape"])
        np.testing.assert_array_equal(occupied,area.travel>0.)
        self.assertGreater(r["area"],.06)
        self.assertLess(r["area"],.1)

    def test_force_trim_is_limited(self):
        loop = Pressure(dict(self.case,sensor_noise=0.))
        for i in range(200):
            loop.sample(.01*i,2.,2.,True)
        self.assertAlmostEqual(loop.z,-.012)
        loop.sample(2.,-90.,2.,True)
        self.assertLessEqual(loop.z,-.01188)

    def test_normal_contact_indices(self):
        b,m,v,*_ = build(self.case)
        monitor = Monitor(b,m,v,Servo(b,m,v))
        for i in range(220):
            mj.mj_step(m,v)
        pairs = monitor.sample(.22,.005,set())
        self.assertGreater(v.ncon,6)
        self.assertEqual(len(pairs),v.ncon)
        for i,pair in enumerate(pairs):
            self.assertEqual(set(pair),set(v.contact.geom[i]))

    def test_reset_clearance(self):
        b,m,v,xml,path,start,finish,release = build(self.case)
        self.assertEqual(m.joint("freepad").type[0],mj.mjtJoint.mjJNT_FREE)
        self.assertEqual(m.joint("mug").type[0],mj.mjtJoint.mjJNT_FREE)
        self.assertEqual(m.neq,2)
        self.assertTrue(0 < start < finish < release < path.duration)
        np.testing.assert_allclose(pattern(self.case)[0],pattern(self.case)[-1])
