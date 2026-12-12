import json
import unittest

import mujoco as mj
import numpy as np

from robot import sink
from robot.ledger import ROOT
from robot.run import expand


class SinkTest(unittest.TestCase):
    def test_rails_are_passive_and_clear_at_rest(self):
        for c in expand(json.loads((ROOT/"scenes/sinkgrid.json").read_text())):
            b,m,v,xml,path,when=sink.build(c)
            self.assertEqual(len(b.arms),2)
            self.assertTrue(all(a==m.geom("floor").id for a,g in v.contact.geom))
            self.assertEqual(m.joint("plate").type[0],mj.mjtJoint.mjJNT_FREE)
            self.assertGreaterEqual(when["drain_end"]-when["drain"],1)
            self.assertAlmostEqual(path.at(1.5)[0][2],sink.DIRTY[2]+2*c["radius"]+c["lip"])
            for name in ["plate","rail1","rail-1"]:
                self.assertNotIn(m.joint(name).id,m.actuator_trnid[:,0])
            for name in ["rail1","rail-1"]:
                self.assertEqual(m.jnt_stiffness[m.joint(name).id],c["spring"])
                self.assertEqual(m.joint(name).type[0],mj.mjtJoint.mjJNT_SLIDE)

    def test_scoring_requires_pressure_motion_and_separate_dwell(self):
        r=sink.Exposure(.11)
        for pos in np.linspace(-.11,.11,120):
            r.sample(sink.RAIL+[0,0,pos],np.eye(3),[.6,3.],.005,"wash")
        (a,b),wet=r.score()
        self.assertEqual(a,0.)
        self.assertGreater(b,.80)
        self.assertEqual(wet,0.)
        for _ in range(20):
            r.sample(sink.RINSE,np.eye(3),[0,0],.005,"rinse")
        self.assertGreater(r.score()[1],.1)
        self.assertLess(r.score()[1],.3)

    def test_limited_loaded_descent(self):
        for c in expand(json.loads((ROOT/"scenes/deepbrush.json").read_text())):
            path,when=sink.trajectory(c)
            speeds=np.diff(path.values[:,2])*1.875/np.diff(path.t)
            self.assertLessEqual(-min(speeds[2:]),.110001)

    def test_tray_drop_moves_reference_and_support(self):
        c=expand(json.loads((ROOT/"scenes/drytray.json").read_text()))[-1]
        b,m,v,xml,path,when=sink.build(c)
        self.assertAlmostEqual(sink.drain_tray(c)[2],.788)
        self.assertAlmostEqual(path.at(when["release"])[0][2],.788+.24+.032)
        self.assertAlmostEqual(m.geom("drybase").pos[2]+m.geom("drybase").size[2],.788-.042)

    def test_valve_travel_is_passive_and_normally_closed(self):
        c=expand(json.loads((ROOT/"scenes/rinsevalve.json").read_text()))[0]
        b,m,v,xml,path,when=sink.build(c)
        self.assertNotIn(m.joint("stem").id,m.actuator_trnid[:,0])
        self.assertAlmostEqual(v.joint("stem").qpos[0],0.)
        self.assertEqual(m.jnt_stiffness[m.joint("stem").id],900.)
        v.joint("stem").qpos[0]=.006
        mj.mj_step(m,v,nstep=350)
        self.assertLess(v.joint("stem").qpos[0],.0005)
        ref=sink.valve_motion(c,when)
        np.testing.assert_allclose(ref.at(0)[0],sink.PARK)
        np.testing.assert_allclose(ref.at(path.duration)[0],sink.PARK)
