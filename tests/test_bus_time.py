import unittest
from types import SimpleNamespace

import mujoco as mj
import numpy as np

from robot.bus_time import SCHEDULES,wire_time,plan,JawPoll,Schedule
from robot.series import Regulator
from robot.wrist_drive import Clock
from tests.test_wrist_drive import setup
from scripts.wire_trials import trials,CASES,CONTROLS,modify


class WireSchedule(unittest.TestCase):
    def test_independent_shared_jaw_delay(self):
        from scripts.rim_clocks import cases
        c=list(cases())
        self.assertEqual(len(c),16)
        self.assertNotIn("shared_only",SCHEDULES)
        for dt in (.00025,.000125):
            a=plan("shared_only",dt)
            b=plan("three",dt)
            self.assertEqual([a.jaw(j) for j in "ab"],[b.jaw(j) for j in "ab"])
            self.assertEqual(a.apply,0)
            self.assertEqual(b.apply,2000)
            for i in (111,135):
                rows=[x for x in c if x["matched_case"]==i and x["dt"]==dt]
                self.assertEqual(len(rows),4)
                for row in rows:
                    self.assertEqual(modify(row,"loop"),rows[0])

    def test_unmodified_transfer_commands_and_steps(self):
        from scripts.wire_transfer import starts,batches
        from scripts.drive_transfer import bases,command
        d=starts("three",.25)
        for i,c in bases().items():
            target=modify(command(c),"three")
            if c["model"]=="sink":
                target["valve_lead"]=.25
            self.assertEqual(d[i],target)
        a=batches("three",.25)
        base=[c for rows in a.values() for c in rows if c["dt"]==.00025]
        fine=[c for rows in a.values() for c in rows if c["dt"]==.000125]
        self.assertEqual(sorted([c["wrist_case"] for c in base]+list(CASES)),list(range(240)))
        self.assertEqual(len(fine),80)
        for c in fine:
            self.assertEqual(c["mode"],"M")
            self.assertEqual(dict(c,dt=.00025),d[c["wrist_case"]])

    def test_bits_and_slots(self):
        self.assertEqual(wire_time(6,4),dict(read_us=1080,write_us=260,total_us=1340))
        self.assertEqual(wire_time(12,4,True)["total_us"],1840)
        self.assertEqual(wire_time(2,2)["total_us"],460)
        for p in SCHEDULES:
            timing=plan(p,.00025)
            self.assertEqual(timing,plan(p,.000125))
        self.assertEqual(plan("three",.00025).jaw("b"),(250,750))
        for change in [Schedule(160,500),Schedule(750,500),Schedule(250,500,True),
                       Schedule(250,1000)]:
            with self.assertRaises(ValueError):
                change.check(.00001)
        with self.assertRaises(ValueError):
            Clock(.005,"counts","four").ticks(.0005,200)
        with self.assertRaises(ValueError):
            Clock(.001,"counts","three").ticks(.00025,200)

    def test_jaw_response_uses_prior_reading(self):
        c=next(trials())
        from robot.series import Spec
        spec=Spec(**c["series"])
        for tag in ("a","b"):
            servo=Regulator(spec,0.)
            servo.goal=6
            measured=Regulator(spec,0.)
            measured.goal=6
            out={}
            bus=JawPoll("three",.00025,tag,out)
            for i in range(8):
                before=servo.command
                self.assertEqual(bus.update(i,servo,.001*i),i in (3,7))
                if i in (3,7):
                    self.assertEqual(servo.command,measured.duty(.001*(i-3+(tag=="b"))))
                else:
                    self.assertEqual(servo.command,before)
            self.assertEqual(out["bus"]["writes"],2)

    def test_wrist_order_delay_hold_and_partial_cycle(self):
        rows=list(trials())
        self.assertEqual(len(rows),6*len(CASES)+len(CONTROLS))
        for key in SCHEDULES:
            c=modify(rows[0],key)
            a,s,m,v,w=setup(c,n=43)
            drive=w.drive
            k=drive.names.index("ayaw")
            target=s.wrist_target.copy()
            target[k]+=.01
            s.wrist_target=target.copy()
            for i in range(43):
                if i==1:
                    s.wrist_target[k]+=.015
                drive.update(i)
                if i<drive.delay:
                    self.assertTrue((v.ctrl[drive.ids]==0.).all())
                if i==drive.delay:
                    self.assertAlmostEqual(drive.goal[k],target[k],delta=.0007)
                mj.mj_step(m,v)
                w.sample()
            checks={}
            w.finish(checks,SimpleNamespace(events={}))
            report=checks["wrist_bus"]
            self.assertEqual(report["order"][0],"roll" if key=="yaw_last" else "yaw")
            self.assertEqual(1000000*w.dt*drive.delay,report["apply_us"])
            self.assertEqual(drive.used,3 if drive.delay==0 else 2)
            self.assertEqual(report["reads"],0 if drive.delay==0 else (28 if key=="stress" else 30))
