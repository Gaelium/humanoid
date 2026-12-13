import unittest
import numpy as np

from robot.machine import AXES
from robot.stand import build
from robot.instruments import loop
from robot.wrist_load import Observer,Plant,TRAVEL,TEETH
from scripts.wrist_gears import trials,intermediate


class Transmission(unittest.TestCase):
    def test_matching_caps_and_travel(self):
        rows=list(trials())
        self.assertEqual(len(rows),60)
        self.assertEqual(sum(r.get("park_down",0)<0 for r in rows),24)
        for teeth in TEETH.values():
            self.assertEqual(tuple(sum(q) for q in teeth),(80,64,78))
        with self.assertRaises(ValueError):
            Plant("m1",False,"pair")
        for c in rows+list(intermediate()):
            b,m,v,_,s=build(c)
            plant=b.wrist_plant
            servo=loop(b,m,v,c)
            obs=Observer(servo,s,2)
            self.assertEqual(obs.plant,plant)
            np.testing.assert_array_equal(np.c_[servo.qmin,servo.qmax],m.jnt_range[servo.jids])
            for j,name in enumerate(AXES[3:]):
                for arm in "ab":
                    tag=arm+name
                    q1,q2=m.joint(tag).range
                    ratio=plant.ratio[j]
                    span=TRAVEL/ratio
                    self.assertGreaterEqual(q1,plant.home[j]-span-1.e-8)
                    self.assertLessEqual(q2,plant.home[j]+span+1.e-8)
                    if name!="yaw":
                        self.assertGreater(q2,np.pi/2)
                    peak=m.actuator(tag).forcerange[1]
                    self.assertLessEqual(peak,3.*ratio)
                    self.assertGreaterEqual(peak,2.85*ratio)
            self.assertAlmostEqual(m.geom("bgearl").size[0],.021 if plant.gears=="stock" else .023)
            self.assertAlmostEqual(m.geom("bpinionl").size[0],.013 if plant.gears=="stock" else .011)

    def test_intermediate_yaw_only(self):
        refs=[r for r in trials() if r["wrist_plant"]["gears"]=="pair" and r.get("park_down",0.)>=0.]
        expanded=list(intermediate())
        self.assertEqual(len(expanded),24)
        for i,row in enumerate(expanded):
            prior=refs[i//2]
            expected=("mid","near")[i%2]
            self.assertEqual(row,dict(prior,wrist_plant=dict(prior["wrist_plant"],gears=expected)))
            plant=Plant(**row["wrist_plant"])
            self.assertAlmostEqual(plant.ratio[0],(42/38,43/37)[i%2])
            np.testing.assert_array_equal(plant.home,[0.,.40,0.])

    def test_measured_and_target_margin(self):
        import mujoco as mj
        from types import SimpleNamespace
        c=list(trials())[2]
        b,m,v,_,s=build(c)
        servo=loop(b,m,v,c)
        obs=Observer(servo,s,2)
        v.actuator("byaw").ctrl[0]=2.65
        mj.mj_step(m,v)
        obs.sample()
        result={}
        mon=SimpleNamespace(events={})
        obs.finish(result,mon)
        x=result["wrist_audit"]["axes"]["byaw"]
        self.assertGreater(x["position_room_rad"],0)
        self.assertLess(x["command_room_rad"],0)
        self.assertEqual(mon.events["motor_travel"],0.)
