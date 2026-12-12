import unittest

import mujoco as mj
import numpy as np

from robot import stand,series
from scripts.series_trials import approaches
from scripts.rack_times import probes


class CoupledJaw(unittest.TestCase):
    def test_elasticity(self):
        for law in series.SPRINGS.values():
            for u in (0.,-.01,.8,-1.07,1.65,2.,-31.,36.):
                self.assertAlmostEqual(law.effort(-law.travel(u),0.),u)
                self.assertAlmostEqual(law.effort(0.,u),-law.drag*u)
            self.assertEqual(law.effort(law.play/2.,0.),0.)
        self.assertAlmostEqual(series.SPRINGS["staged"].travel(36.),.00229)

    def test_one_motor_only(self):
        _,old,*_=stand.build(probes()[0])
        b,m,v,*_=stand.build(approaches()[-6])
        self.assertAlmostEqual(m.body_mass.sum(),old.body_mass.sum())
        for tag in "ab":
            for key in ("roll","pitch","lift"):
                np.testing.assert_allclose(m.actuator(tag+key).gainprm,old.actuator(tag+key).gainprm)
            motor=m.actuator(tag+"input")
            gains=[old.actuator(tag+k).gainprm[0] for k in "lr"]
            self.assertAlmostEqual(motor.gainprm[0],np.mean(gains))
            np.testing.assert_array_equal(m.actuator(tag+"l").gear,np.zeros(6))
            v.actuator(tag+"l").ctrl[0]=36.
            v.actuator(tag+"r").ctrl[0]=36.
        mj.mj_forward(m,v)
        np.testing.assert_equal([v.joint(tag+k).qfrc_actuator[0] for tag in "ab" for k in "lr"],np.zeros(4))

    def test_transmitted_load(self):
        for c in approaches()[::12]:
            b,m,v,*_=stand.build(c)
            audit=series.Audit(b,v,{})
            self.assertIn("jaw_unknown",audit.flags())
            for d in (.0008,-.0012,.0026):
                v.joint("binput").qpos[0]=(.032-d)/series.R
                v.joint("binput").qvel[0]=.4
                audit.before()
                mj.mj_forward(m,v)
                f=audit.readers[0].force
                self.assertLess(f*d,0.)
                self.assertAlmostEqual(v.joint("bl").qfrc_passive[0],f)
                self.assertAlmostEqual(v.joint("br").qfrc_passive[0],f)
                self.assertAlmostEqual(v.joint("binput").qfrc_passive[0],
                                       -2*series.R*f-.4*series.M1.viscous)
                audit.observe(0.)
            self.assertIn("spring_force",audit.flags())
            self.assertNotIn("jaw_unknown",audit.flags())

    def test_transport_delay(self):
        spec=series.Spec("m1","staged")
        loop=series.Regulator(spec,3.2)
        loop.request(-1.07,.032,.032)
        self.assertEqual(loop.voltage(3.2),0.)
        self.assertAlmostEqual(loop.demand,.032-.005*spec.touch)
        loop.request(-1.07,.032,.032)
        self.assertLess(loop.voltage(3.2),0.)
        self.assertLessEqual(abs(loop.voltage(5.3)),series.CTRL)
        with self.assertRaises(ValueError):
            series.Spec("m1","linear",touch=.1)
        with self.assertRaises(ValueError):
            stand.build(dict(approaches()[0],linked=False))

    def test_projection(self):
        from robot.rim import projected
        h=np.array([.009,.075,.026])
        z=np.array([0.,0.,1.])
        # A deliberately spurious 80 mm witness cannot increase the certified gap.
        for axis in (z,-z):
            for gap in (.012,-.00004):
                for dr in (np.zeros(3),np.array([.032,-.08,.068])):
                    radial=projected(np.array([.009+.135+gap,0.,0.]),axis,h,.135,.004,dr)
                    axial=projected(np.array([0.,0.,.026+.004+gap]),axis,h,.135,.004,dr)
                    self.assertAlmostEqual(radial,gap)
                    self.assertAlmostEqual(axial,gap)
        corner=np.array([.009+.10,.075+.10,0.])
        self.assertAlmostEqual(projected(corner,z,h,.135,.004,z),np.sqrt(.02)-.135)

    def test_patch_force(self):
        from robot import cycle
        from robot.rim import Patch
        from scripts.series_arm import commands
        c=list(commands())[8]
        b,m,v,*_=cycle.build(c)
        audit=series.Audit(b,v,{})
        rec={}
        p=Patch(m,v,m.geom("ceramic").id,rec)
        p.guard(audit)
        v.joint("binput").qpos[0]-=.1
        audit.before()
        mj.mj_step(m,v)
        p.watch(0.,.0005)
        p.measure(0.,.005)
        self.assertEqual(rec["drive_source"],"spring")
        self.assertAlmostEqual(rec["drive"][0][3],-1.4325)
        self.assertIsNone(rec["contact_mm"])
        self.assertGreater(rec["bound_mm"],2.)

    def test_release_clock(self):
        from scripts.series_release import tests
        c=list(tests())[6]
        b,m,v,*_=stand.build(c)
        audit=series.Audit(b,v,{})
        rec={}
        r=series.Release(v,audit,rec,v.joint("trigger").qpos)
        loop=audit.tags["b"].loop
        a=loop.demand
        loop.request(10.,.032,.032)
        self.assertAlmostEqual(loop.demand-a,.021*.005)
        loop.request(-10.,.032,.032)
        self.assertAlmostEqual(loop.demand-a,(.021-.015)*.005)
        for i in range(1001):
            t=i*.0005
            v.joint("bl").qvel[0]=.075 if i==203 else 0.
            audit.before()
            r.observe(t,.1)
        x=rec["separation"]
        self.assertEqual(len(x["series"]),101)
        self.assertAlmostEqual(x["peak"][0],2.)
        self.assertAlmostEqual(x["slider_mm_s"],75.)
        self.assertAlmostEqual(x["mean_mm_s"],37.5)
        self.assertAlmostEqual(x["differential_mm_s"],37.5)
        with self.assertRaises(ValueError):
            series.Spec("m6","staged",opening=.045)

    def test_moving_face(self):
        from robot import sink,rim
        from scripts.pad_mount import cases
        rows=cases()
        for i in (0,3):
            _,old,*_=sink.build(rows[i])
            b,m,v,*_=sink.build(rows[i+6])
            self.assertAlmostEqual(m.body_mass.sum(),old.body_mass.sum())
            self.assertAlmostEqual(m.body("blshoe").mass[0],.065)
            mon=series.Audit(b,v,{})
            v.joint("brface").qpos[0]=.00126
            v.joint("blface").qvel[0]=.034
            v.joint("bl").qvel[0]=.009
            mon.before()
            mon.observe(.001)
            self.assertAlmostEqual(mon.data["b"]["face_mm_s"],43.)
            self.assertEqual(list(mon.flags()),["face_speed","face_stop"])
            support=rim.Support(m,v,rows[i],{},set())
            self.assertEqual(len(support.index),4 if not i else 6)
        with self.assertRaises(ValueError):
            series.Spec("m1","staged",face=-1.)
