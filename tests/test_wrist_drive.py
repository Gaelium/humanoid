import unittest
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from robot.stand import build
from robot.instruments import loop
from robot.wrist_load import Observer,ALLOW
from robot.wrist_drive import Clock,levels,current,RATE,COUNT
from scripts.wrist_voltage import controls,apply,repeats,trials


def setup(c,n=24):
    b,m,v,_,s=build(c)
    servo=loop(b,m,v,c,s.base)
    obs=Observer(servo,s,n)
    return s,servo,m,v,obs


class WristClock(unittest.TestCase):
    def test_rate_and_units(self):
        self.assertEqual(len(list(trials())),48)
        self.assertEqual(Clock(.001,"exact").ticks(.00025,200),4)
        for period in (.002,.0001,.006):
            with self.assertRaises(ValueError):
                Clock(period,"counts").ticks(.00025,200)
        self.assertAlmostEqual(levels(.51*RATE,RATE),RATE)
        self.assertAlmostEqual(levels(-1.4*COUNT,COUNT),-COUNT)
        self.assertAlmostEqual(current(-1.,3.),.9)

    def test_ideal_effort_and_held_drag(self):
        for c in controls()[::4]:
            a,s,m,v,b=setup(c)
            a2,s2,m2,v2,d=setup(apply(c,0))
            ids=d.ids
            np.testing.assert_allclose(m.actuator_forcerange,m2.actuator_forcerange)
            np.testing.assert_allclose(m.actuator_gainprm[ids,0],d.drive.kp)
            np.testing.assert_allclose(-m.actuator_biasprm[ids,2],d.drive.kd)
            np.testing.assert_array_equal(v2.ctrl[ids],0.)
            for state,servo,model,data in ((a,s,m,v),(a2,s2,m2,v2)):
                data.qvel[servo.dof.reshape(-1,6)[:,3:].ravel()]=np.linspace(-.04,.04,6)
                servo.drive(*state.command(0.)[:3])
            d.drive.update(0)
            self.assertLess(abs(v2.ctrl[ids]).max(),ALLOW)
            mj.mj_step(m,v)
            mj.mj_step(m2,v2)
            np.testing.assert_allclose(v.actuator_force[ids],v2.actuator_force[ids],atol=1.e-9)
            d.sample()
            d.finish({},SimpleNamespace(events={}))

    def test_quantized_and_delayed(self):
        for c in [next(repeats(3)),next(repeats(2))]:
            a,s,m,v,b=setup(c)
            drive=b.drive
            enc=s.sensor.zero[s.wrist_index]
            self.assertGreater(abs(enc).max(),0.)
            for i in range(24):
                if not i%20:
                    old=v.ctrl[b.ids]
                    s.drive(*a.command(i*b.dt)[:3])
                    np.testing.assert_array_equal(old,v.ctrl[b.ids])
                    np.testing.assert_array_equal(s.previous[b.ids],s.wrist_target)
                drive.update(i)
                mj.mj_step(m,v)
                b.sample()
            checks={}
            b.finish(checks,SimpleNamespace(events={}))
            self.assertEqual(checks["wrist_pwm"]["count"],24//drive.every+int(24%drive.every>0))
            np.testing.assert_allclose(drive.data[0]*1000,np.rint(drive.data[0]*1000),atol=1.e-9)
            self.assertEqual(len(checks["wrist_pwm"]["axes"]),6)

    def test_gate_and_clock_skip(self):
        from robot.wrist_drive import DemandWindow
        c=apply(controls()[0],2)
        _,s,m,v,b=setup(c)
        s.wrist_target[0]+=1.
        s.wrist_target[b.names.index("apitch")]+=1.
        film=DemandWindow(b,"apitch")
        b.drive.update(0)
        self.assertEqual(v.ctrl[b.ids[0]],ALLOW)
        for _ in range(4):
            mj.mj_step(m,v)
            b.sample()
        mon=SimpleNamespace(events={})
        b.finish({},mon)
        self.assertIn("wrist_voltage",mon.events)
        window=film.read()
        self.assertGreater(window["request_pct"],79.)
        self.assertEqual(window["held_pct"],79.)
        self.assertEqual(window["clip_ms"],1.)
        self.assertEqual(window["peak_s"],0.)
        with self.assertRaises(ArithmeticError):
            film.read()
        with self.assertRaises(ArithmeticError):
            b.sample()
