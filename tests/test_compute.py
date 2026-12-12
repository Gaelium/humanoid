import json
import unittest
import numpy as np

from robot import compute
from robot.ledger import ROOT
from robot.run import expand


class Compute(unittest.TestCase):
    def setUp(self):
        self.c = expand(json.loads((ROOT/"scenes/flexlegacy.json").read_text()))[0]

    def test_physical_starts(self):
        _,d,xml = compute.start(self.c)
        _,control,sealed = compute.start(dict(self.c,slot=False))
        np.testing.assert_array_equal(d.qpos,control.qpos)
        np.testing.assert_array_equal(d.ctrl,control.ctrl)
        self.assertIn('name="outer1"',xml)
        self.assertNotIn('name="outer1"',sealed)
        self.assertEqual(d.flexvert_xpos.shape,(35,3))
        self.assertTrue((d.ctrl!=0).any())

    def test_per_world_limits(self):
        init = np.zeros((35,3))
        x = np.zeros((2,35,3))
        x[1,0,2] = -.015
        m,e = compute.evaluate(self.c,init,x,np.array([.5,.2]),np.array([.015,.29,0,7,15,2]))
        self.assertEqual(m["spread_mm"],15.)
        self.assertEqual(set(e),{"warning","step_count","repeatability","shift","strain"})

    def test_legacy_cpu_control(self):
        row={}
        compute.solve(dict(self.c,steps=8),row)
        self.assertEqual(row['outcome'],'pass')
        self.assertGreater(row['metrics']['displacement_mm'],0)
        self.assertNotIn("world_steps_s",row['metrics'])
