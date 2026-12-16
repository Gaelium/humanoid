"""Mechanism isolation and common-window comparisons for simulated holds."""
from types import SimpleNamespace
from unittest import TestCase

import numpy as np

from cxsense import drive_alarm, response, relief, relief_study


class Proximal(TestCase):
    def test_only_distal_joint_goals_change(self):
        limits = np.ones(12)
        a = response.Remote("Settle",limits,-limits,limits)
        b = relief.Proximal("Proximal",limits,-limits,limits)
        request = response.Request(.4*limits,.22,.5,SimpleNamespace(force=(None,)*4))
        for m in (a,b):
            m.signal(0,-limits,.10)
        for i in range(22):
            x,y = a.sender(i,request),b.sender(i,request)
            self.assertEqual((x.position,x.velocity,x.jaws),(y.position,y.velocity,y.jaws))
            expected = x.joints.copy()
            expected[relief.WRISTS] = request.joints[relief.WRISTS]
            np.testing.assert_array_equal(expected,y.joints)
            self.assertEqual(set(np.flatnonzero(x.joints!=y.joints)),
                             set(relief.WRISTS) if i>=5 else set())

    def test_slow_test_is_causal_on_every_tick(self):
        v = np.ones(6)
        model = (v*.0001,v*100,v*10,v*10,v)
        q = np.zeros((120,6))
        u = q.copy()
        u[20:63,0] = .2
        online = relief.Slow(*model)
        self.assertEqual([online.observe(a,b) for a,b in zip(q,u)],
                         drive_alarm.demand(q,u,*model)[0].any(axis=1).tolist())

    def test_follow_late_load_through_end(self):
        values = np.zeros((330,2))
        values[10] = (1,10)
        base = dict(samples=330,contacts_ms=dict(first=50),loads=relief.loads(values,10))
        values[10] = (1,5)
        row = dict(base,events=["collision","park"],credited=0,delivery_ms=45,
                   alarm_ms=75,loads=relief.loads(values,10))
        before = dict(base,events=["collision","tip","traction","park"])
        self.assertTrue(relief.compare(before,row)["eligible"])
        self.assertFalse(relief.compare(before,dict(row,events=["wrist_voltage"]))["eligible"])
        values[250] = (1,8)
        score = relief.compare(before,dict(row,loads=relief.loads(values,10)))
        self.assertLess(score["changes"]["first_s"]["impulse_Ns"],0)
        self.assertGreater(score["changes"]["remaining"]["impulse_Ns"],0)
        self.assertFalse(score["eligible"])
        for change in (dict(credited=1),dict(alarm_ms=45),dict(delivery_ms=40)):
            self.assertRaises(ValueError,relief.compare,before,dict(row,**change))

    def test_same_rows_cannot_hide_a_failed_scene(self):
        data,prior = {},{}
        base = dict(samples=330,contacts_ms=dict(first=50),events=["collision","tip"],
                    loads={k:dict(peak_N=10,impulse_Ns=10,contact_ms=100)
                           for k in ("first_s","remaining")})
        alt = dict(base,events=["collision"],credited=0,delivery_ms=45,alarm_ms=75,
                   loads={k:dict(peak_N=8,impulse_Ns=9,contact_ms=110)
                          for k in ("first_s","remaining")})
        for case in relief_study.first.CASES:
            prefix = case+"/A/"
            prior[prefix+"Original"] = base
            prior[prefix+"Freeze"] = prior[prefix+"Settle"] = alt
            for method,p in relief.VARIANTS:
                data[prefix+method+"/"+p] = alt
        data["plate/room/A/Slow/Proximal"] = dict(alt,events=["collision","duty"])
        data["bin/both/A/Braked/Proximal"] = dict(alt,events=["tip"])
        results,advance = relief_study.score(data,prior)
        self.assertEqual(len(results),10)
        self.assertFalse(advance["Braked/Proximal"] or advance["Slow/Proximal"])
        self.assertTrue(advance["Slow/Settle"])
