from types import SimpleNamespace
import unittest
import mujoco as mj
import numpy as np

from robot import stand,instruments
from robot.rack import NO_LOAD,STALL
from robot.wrist_load import Observer,axis,flow,longest,FilmWindow
from scripts.wrist_trials import cases


class WristLimits(unittest.TestCase):
    def test_actual_force_range_and_integration_fields(self):
        inputs=list(cases())
        self.assertEqual(len(inputs),24)
        c=inputs[0]
        b,m,v,_,s=stand.build(c)
        servo=instruments.loop(b,m,v,c,s.base)
        obs=Observer(servo,s,200)
        j=m.actuator("bpitch").id
        self.assertAlmostEqual(m.actuator_forcerange[j,1],4.926726548)
        v.actuator_force[:]=0.
        v.actuator_force[j]=4.926726548
        servo.sense()
        self.assertEqual(servo.saturated,1)
        self.assertEqual(servo.nominal_saturated,0)
        for i in range(200):
            v.ctrl[servo.ids]=v.qpos[servo.q]
            v.ctrl[j]+=.04 if i<30 else -.01
            before=v.qvel[servo.dof].copy()
            mj.mj_step(m,v)
            obs.sample()
            np.testing.assert_allclose(v.actuator_velocity[servo.ids],before,atol=1.e-12)
        window=FilmWindow(obs,"bpitch")
        values,fields=window.read()
        with self.assertRaises(ValueError):
            window.read()
        self.assertEqual(len(fields),4)
        self.assertAlmostEqual(values["applied"],4.926726548)
        self.assertGreater(values["request"],values["applied"])
        self.assertAlmostEqual(values["demand_60"],.4*values["request"])
        checks={}
        mon=SimpleNamespace(events={})
        obs.finish(checks,mon)
        out=checks["wrist_audit"]
        self.assertEqual(len(out["axes"]),6)
        self.assertEqual(out["nominal_fraction"],0.)
        self.assertIn("wrist_clamp",mon.events)
        peak=out["axes"]["bpitch"]
        self.assertAlmostEqual(peak["applied_Nm"],4.926726548)
        self.assertGreater(peak["requested_Nm"],5.)
        self.assertGreater(peak["clipped_ms"],0.)
        self.assertEqual(peak["clipped_ms"],values["clipped_ms"])
        self.assertEqual(peak["first_s"],0.)
        self.assertLess(peak["reconstruction_Nm"],1.e-8)
        self.assertLessEqual(len(out["windows"]["peak"]["values"]),41)

    def test_signed_drive(self):
        a=np.full(10,STALL*.5)
        speed=np.full(10,NO_LOAD*.7)
        forward=flow(a,speed,1.,.5,.001)
        back=flow(a,-speed,1.,.5,.001)
        self.assertAlmostEqual(forward["duty"],.7+.25/.9)
        self.assertAlmostEqual(back["duty"],.7-.25/.9)
        self.assertAlmostEqual(forward["over_duty_ms"],10.)
        self.assertEqual(back["over_duty_ms"],0.)
        self.assertAlmostEqual(back["negative_J"],-forward["positive_J"])
        self.assertEqual(longest([1,1,0,1,1,1]),3)
        self.assertEqual(longest([0,0]),0)
        self.assertEqual(longest([1]),1)

    def test_bad_reconstruction(self):
        a=np.zeros(2)
        with self.assertRaises(ArithmeticError):
            axis(a,a+5.,a,4.,1.,.001,lambda t:"Unknown")
