import json
from pathlib import Path
from unittest import TestCase

import numpy as np

from cxsense import alarm_clock as clock, clock_study, overload

ROOT = Path(__file__).resolve().parents[1]/"cxsense"


class PhaseTest(TestCase):
    def setUp(self):
        self.t = dict(collision=.200,tip=.320,traction=.380)
        self.u = np.zeros((120,6))
        self.u[40:,0] = .2

    def signals(self):
        unit = np.ones(6)
        return clock.observe(np.zeros_like(self.u),self.u,unit*.01,unit*100.,unit*10.)

    def test_all_phases_and_servo_ticks(self):
        self.assertEqual(clock_study.Capture.fps,200)
        observed = self.signals()
        self.assertEqual(len(observed),22)
        self.assertEqual(observed[1,0],205)
        self.assertEqual(observed[10,0],250)
        self.assertEqual(observed[10,9],295)
        with self.assertRaisesRegex(ValueError,"outside"):
            clock.score({**observed,(2,0):205},self.t)
        with self.assertRaisesRegex(ValueError,"Missing phase"):
            clock.score({},self.t)
        self.u[:]=0.
        self.assertEqual(set(self.signals().values()),{None})

    def test_round_trip_and_first_event(self):
        marks = clock.score(self.signals(),self.t)
        out = clock.summary([dict(id="1",phases=marks)])
        self.assertEqual(out["slowest_eligible_hz"],dict(local=20,remote=40))
        self.assertEqual(out["hz"]["20"]["budgets"]["remote"]["min_lead_ms"]["tip"],-20)
        self.assertEqual(out["hz"]["20"]["budgets"]["local"]["min_lead_ms"]["traction"],80)
        self.assertEqual(out["hz"]["40"]["counts"],dict(timely=5))
        at_tip = clock.score(self.signals(),dict(self.t,tip=.3))
        self.assertEqual(clock.summary([dict(id="a",phases=at_tip)])["slowest_eligible_hz"]["local"],40)

    def test_unsafe_cases_never_qualify(self):
        observed = self.signals()
        ok = dict(id="ok",phases=clock.score(observed,self.t))
        for bad in ({},dict(self.t,collision=.310),dict(self.t,tip=.204)):
            out = clock.summary([ok,dict(id="bad",phases=clock.score(observed,bad))])
            self.assertEqual(out["slowest_eligible_hz"],dict(local=None,remote=None))
        with self.assertRaisesRegex(ValueError,"both time"):
            clock.score(observed,dict(collision=0.,tip=.05))
        with self.assertRaises(ValueError):
            clock.summary([ok,ok])

    def test_full_camera_and_alarm_report(self):
        data = json.loads((ROOT/"cxwheel02.json").read_bytes())
        baseline = json.loads((ROOT/"cxwheel01.json").read_bytes())
        control = {r["sha256"]:r for r in baseline["recordings"]}
        for row in data["recordings"]:
            prior = control.pop(row["tape"])
            for k,v in row["scores"]["P"].items():
                self.assertEqual(prior["policies"]["P"][k],v)
            self.assertEqual(row["alarm"],overload.collision(row["alarm_s"],row["contact_s"]))
            self.assertEqual(sum(row["camera"].values()),row["windows"])
            self.assertEqual(row["scores"]["Camera"]["missed"]+row["known_motion"]+
                             row["unavailable_moving"],row["moving"])
            for simpler,richer in (("P","PL"),("Camera","PC"),("PL","PLC"),("PC","PLC")):
                a,b = row["scores"][simpler],row["scores"][richer]
                self.assertLessEqual(b["missed"],a["missed"])
                self.assertGreaterEqual(b["quiet_holds"],a["quiet_holds"])
        self.assertFalse(control)
        self.assertEqual(data["gpu_frames"],8534)
        for k,v in overload.summarize(data["recordings"]).items():
            self.assertEqual(v,data[k])
        self.assertTrue(data["matches"])
        self.assertLessEqual(data["max_geometry"],1.e-12)
        self.assertEqual(data["controls"]["n"],60)
        for k in ("different_article","different_mask","different_pixels"):
            self.assertEqual(data["controls"][k],0)
        self.assertEqual(data["alarm_counts"],{"timely":2,"absent":18})
        self.assertEqual([data["policies"][k]["missed"] for k in ("P","Camera","PC","PL","PLC")],
                         [21,37,8,0,0])
