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

    def test_common_home_and_separate_observations(self):
        cases=expand(json.loads((ROOT/"scenes/washpilot.json").read_text()))
        homes=[]
        for c in cases[-2:]:
            _,m,v,_,p,w=sink.build(c)
            homes.append(p.at(0)[0])
            # The two manufactured arm lengths can each differ by 0.35 mm.
            self.assertLessEqual(np.linalg.norm(v.site("btcp").xpos-homes[-1]),.000701)
            self.assertLess(p.duration,60.)
            s=sink.depth.Synthetic(sink.CAMERA,c["seed"])
            seen,errors=sink.observe(s,m,v,sink.DIRTY,sink.drain_tray(c))
            self.assertFalse(errors)
            self.assertEqual(seen["radius"],c["radius"])
            self.assertLess(np.linalg.norm(np.array([seen["dx"],seen["dy"]])-[c["dx"],c["dy"]]),.005)
            u=sink.valve_motion(c,w)
            np.testing.assert_allclose(u.at(p.duration)[0],sink.PARK)
        np.testing.assert_allclose(homes[0],homes[1])

    def test_flow_annotation_is_not_a_surface(self):
        c=expand(json.loads((ROOT/"scenes/washcheck.json").read_text()))[270]
        _,m,v,*_=sink.build(c)
        readings=[]
        for alpha in (0.,.22):
            for s in (-1,1):
                m.geom(f"fan{s}").rgba[3]=alpha
            cam=sink.depth.Synthetic(sink.CAMERA,c["seed"])
            readings.append(sink.range_image(cam,m,v))
            self.assertAlmostEqual(m.geom("fan1").rgba[3],alpha)
        np.testing.assert_array_equal(*readings)
        with self.assertRaises(AttributeError):
            sink.range_image(None,m,v)
        self.assertAlmostEqual(m.geom("fan-1").rgba[3],.22)

    def test_blocked_tray(self):
        c=expand(json.loads((ROOT/"scenes/washfault.json").read_text()))[2]
        _,m,v,*_=sink.build(c)
        sensor=sink.depth.Synthetic(sink.CAMERA,c["seed"])
        seen,errors=sink.observe(sensor,m,v,sink.DIRTY,sink.drain_tray(c))
        self.assertIsNone(seen)
        self.assertEqual(errors,["occupied","occupied"])

    def test_impact_is_not_suppressed_by_sample_rate(self):
        loads=np.zeros((30,2))
        loads[4:6,1]=18.
        u=sink.brush_transient(loads,.0005)
        np.testing.assert_allclose(u["brush_hot_ms"],[0.,1.])
        np.testing.assert_allclose(u["brush_over_Ns"],[0.,.003])
        np.testing.assert_allclose(u["brush_window_N"],[0.,3.6])
        c=expand(json.loads((ROOT/"scenes/washview.json").read_text()))[117]
        _,m,v,*_=sink.build(dict(c,slider_scale=.46,bristle_s=.009))
        self.assertAlmostEqual(m.body("rail1").mass[0],.111*.46)
        self.assertAlmostEqual(m.geom("rail1").solref[0],.009)
        self.assertAlmostEqual(m.geom("ceramic").solref[0],.005)

    def test_clearance_is_for_the_entire_rotated_disc(self):
        from scripts.rinse_space import spacing
        a,b=expand(spacing())[:2]
        self.assertAlmostEqual(sink.projection(.120,.006,0.),.120)
        self.assertAlmostEqual(sink.projection(.120,.006,-1.),.006)
        self.assertAlmostEqual(sink.projection(.120,.006,.60),.0996)
        for case in (a,b):
            _,m,v,xml,p,w=sink.build(case)
            r,n=sink.stations(case)
            self.assertAlmostEqual(v.geom("rail1").xpos[0],r[0])
            for tag in ("spray1","fan-1"):
                self.assertAlmostEqual(v.geom(tag).xpos[0],n[0])
            self.assertAlmostEqual(p.at(w["wash"])[0][0],r[0])
            self.assertAlmostEqual(p.at(w["rinse"])[0][0],n[0])
        self.assertAlmostEqual(n[0]-.120-.277,.020)
        self.assertAlmostEqual(r[0]-sink.LENGTH-sink.BRUSH_RADIUS-n[0]-.120,.020)
