from types import SimpleNamespace
from unittest import TestCase

import numpy as np

from cxsense import drive_alarm as alarm, drive_study as study


class MeasuredDemand(TestCase):
    def setUp(self):
        self.q = np.zeros((30,6))
        self.u = np.zeros_like(self.q)
        self.v = np.ones(6)
        self.step = self.v*.0001
        self.kp = self.v*100.
        self.peak = self.v*10.
        self.kd = self.v*10.

    def measured(self):
        return alarm.observe(self.q,self.u,self.step,self.kp,self.peak,self.kd,self.v)

    def command(self,axis,sign):
        self.q[:,axis] = np.minimum(np.arange(30),10)*.003*sign
        self.u[:,axis] = self.q[:,axis]
        self.u[10:,axis] += sign*.2

    def test_direction_and_delay(self):
        for sign in (-1,1):
            self.command(0,sign)
            clocks,detail = self.measured()
            self.assertEqual(clocks,dict(Word=55,Slow=60,Braked=60,Lift=60))
            self.assertEqual(detail["a lift"],60)
            self.u[10:,0] -= sign*.4
            clocks,_ = self.measured()
            self.assertEqual(clocks["Slow"],60)
            self.assertIsNone(clocks["Braked"])

    def test_motion_reversal_missing_history_and_quantization(self):
        self.command(2,1)
        clocks,_ = self.measured()
        self.assertEqual(clocks["Braked"],60)
        self.assertIsNone(clocks["Lift"])
        self.step[2] = .002
        self.assertIsNone(self.measured()[0]["Slow"])
        self.u[2,2] = np.nan
        with self.assertRaises(ValueError):
            self.measured()

    def test_threshold_with_no_approach_or_insufficient_history(self):
        self.u[:,0] = .2
        self.assertEqual(self.measured()[0],dict(Word=5,Slow=10,Braked=None,Lift=None))
        self.kd[0] = 1100.
        self.assertIsNone(self.measured()[0]["Slow"])

    def test_causal_first_alarm(self):
        self.command(3,-1)
        prior = self.measured()
        self.u[15:,3] = 0.
        self.q[15:,3] = 0.
        self.assertEqual(self.measured(),prior)

    def test_contact_clock_matches_sustained_sample_rule(self):
        flags = np.array([0,1,0,1,1,1,0,1,1,1,1,1],bool)
        self.assertEqual(alarm.contacts(flags),dict(first=5,sustained=35,confirmed=50,reported=30))
        self.assertEqual(alarm.contacts(np.ones(8,bool))["reported"],0)
        self.assertIsNone(alarm.contacts(flags[:10])["reported"])
        with self.assertRaises(ValueError):
            alarm.contacts(flags.astype(int))

    def test_monitor_pairs(self):
        mon = SimpleNamespace(robot={1,2},ground={2},floor=10)
        self.assertFalse(study.blocked(mon,[(2,10),(3,7),(1,5)],{(5,1)}))
        self.assertTrue(study.blocked(mon,[(1,3),(2,10)],set()))

    def test_compare_timing_and_balanced_alarms(self):
        times = dict(collision=100,tip=150,traction=225)
        clear = dict(collision=None,tip=None,traction=None)
        a = {k:alarm.score(110,times) for k in alarm.METHODS}
        b = {k:alarm.score(None,clear) for k in alarm.METHODS}
        a["Proxy"] = alarm.score(70,times)
        b["Word"] = alarm.score(20,clear)
        out = alarm.summarize([dict(id="a",methods=a),dict(id="b",methods=b)])
        self.assertEqual((out["Word"]["gains"],out["Word"]["losses"]),(1,1))
        self.assertTrue(out["Braked"]["budgets"]["local"]["advance"])
        self.assertFalse(out["Braked"]["budgets"]["remote"]["advance"])
        self.assertFalse(out["Word"]["budgets"]["local"]["advance"])
