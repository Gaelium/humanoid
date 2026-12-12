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

    def test_continuous_dishwasher_layout(self):
        from robot import cycle
        from robot.ledger import ROOT
        from robot.run import expand
        import json
        for c in expand(json.loads((ROOT/"scenes"/"clearbar.json").read_text())):
            b,m,v,xml,plan,duration,source,finish=cycle.build(c)
            self.assertEqual(len(b.arms),2)
            self.assertEqual([s.name for s in plan if s.grip()],list(cycle.STAGES))
            for a,d in zip(plan,plan[1:]):
                np.testing.assert_allclose(a.pose(a.path.duration),d.pose(0),atol=1e-9)
            self.assertFalse(any(a!=m.geom("floor").id for a,g in v.contact.geom))
            self.assertEqual(m.joint("plate").type[0],mj.mjtJoint.mjJNT_FREE)

    def test_rolling_stops_have_positive_clearance(self):
        from robot import cycle
        from robot.ledger import ROOT
        from robot.run import expand
        import json
        for scene,clearance in (("rollstop",.005),("rollcheck",.008)):
            c=expand(json.loads((ROOT/"scenes"/(scene+".json")).read_text()))[0]
            b,m,v,xml,*_=cycle.build(c)
            for tag in ("tray","well"):
                stop=m.geom(tag+"stop1")
                near=(stop.pos[0]-m.geom(tag+"stop-1").pos[0])*.5-stop.size[0]
                self.assertAlmostEqual(near-math.sqrt(.135**2-(.135-.011)**2),clearance)

    def test_passive_tray_tangent_and_free_plate(self):
        from robot import cycle
        from robot.ledger import ROOT
        from robot.run import expand
        import json
        c=expand(json.loads((ROOT/"scenes"/"saddle.json").read_text()))[0]
        b,m,v,xml,plan,duration,source,finish=cycle.build(c)
        for sign in [-1,1]:
            geom=m.geom(f"trayv{sign}")
            normal=v.geom(geom.id).xmat.reshape(3,3)[:,2]
            self.assertLess(normal[0]*sign,0)
            d=(source+[0,0,.135]-geom.pos)@normal-geom.size[2]
            self.assertAlmostEqual(d,.135,places=8)
        self.assertTrue(all(a==m.geom("floor").id for a,g in v.contact.geom))

    def test_slow_path_preserves_dwell_and_lift_speed(self):
        from robot.cycle import program
        from robot.ledger import ROOT
        from robot.run import expand
        from robot.machine import DESIGNS
        import json
        cases=expand(json.loads((ROOT/"scenes/softdish.json").read_text()))
        for a,b in [(cases[0],cases[1]),(cases[8],cases[9])]:
            offset=DESIGNS[b["design"]].offset
            original,t0,*_=program(a)
            altered,t1,*_=program(b)
            self.assertLess(t0,t1)
            self.assertLess(t1,150.)
            for old,new in zip(original,altered):
                np.testing.assert_allclose(old.path.values,new.path.values)
                if old.grip():
                    self.assertAlmostEqual(old.path.t[2]-old.path.t[1],new.path.t[2]-new.path.t[1])
                    np.testing.assert_allclose(old.pose(old.release),new.pose(new.release))
                t=np.arange(0,new.path.duration,.015)
                p=np.array([new.pose(u) for u in t])
                self.assertLess(max(-np.diff(p[:,2]+offset*np.sin(p[:,4]))/.015),.09601)
