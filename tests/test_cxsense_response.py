"""Causality, guard conditions, scoring and evidence gates before intervening."""
import copy
from types import SimpleNamespace
from unittest import TestCase

import numpy as np

from cxsense import response, drive_alarm, response_study as study


class Pregrasp(TestCase):
    def test_numerical_error_is_a_required_observation(self):
        old = dict(error=dict(dx_mm=1.2,meets=True))
        study.validate_execution(dict(old,executed=1),old)
        for result in (dict(executed=0,error="trace"),dict(executed=1),
                       dict(old,executed=0),dict(error=dict(dx_mm=0),executed=1)):
            self.assertRaises(ValueError,study.validate_execution,result,old)

    def setUp(self):
        self.v = np.ones(12)
        self.jaws = SimpleNamespace(force=(None,)*4)
        self.open = response.Request(self.v*.4,.2,.3,self.jaws)

    def client(self,policy):
        return response.Remote(policy,self.v,-self.v,self.v)

    def test_matched_words_through_return_and_speed_limited_settle(self):
        current = response.Request(self.v*.3,.35,.4,self.jaws)
        for p in response.POLICIES:
            s = self.client(p)
            s.signal(3,-self.v,.15)
            for i in range(3,8):
                self.assertIs(s.sender(i,self.open),self.open)
            sent = s.sender(8,current)
            next_sent = s.sender(9,current)
            if p=="Original":
                self.assertIs(sent,current)
                self.assertIsNone(s.changed)
                continue
            self.assertEqual(s.changed,8)
            self.assertEqual(sent.velocity,0.)
            self.assertIs(sent.jaws,self.jaws)
            self.assertEqual(sent.position,.2 if p=="Freeze" else .15)
            delta = 0. if p=="Freeze" else .005
            np.testing.assert_allclose(sent.joints,(.4-delta)*self.v)
            np.testing.assert_allclose(next_sent.joints,(.4-delta*2)*self.v)

    def test_no_closing_or_loaded_override(self):
        closed = response.Request(self.v*.4,.2,.3,SimpleNamespace(force=(None,None,-1.,-1.)))
        for tick in (0,2,5):
            s = self.client("Settle")
            s.signal(0,self.v,.15)
            for i in range(5):
                s.sender(i,closed if i==tick else self.open)
            with self.assertRaisesRegex(ValueError,"pre-grasp"):
                s.sender(5,closed if tick==5 else self.open)

    def test_delivery_checks_every_word(self):
        ref = np.zeros((35,22))
        actual = ref.copy()
        self.assertIsNone(response.delivery(ref,actual,10,None))
        actual[21,15] = 1.
        self.assertEqual(response.delivery(ref,actual,10,15),55)
        self.assertRaises(ValueError,response.delivery,ref,actual,10,None)
        actual[18,12] = 1.
        self.assertRaises(ValueError,response.delivery,ref,actual,10,15)

    def test_stream_equals_batched_braking(self):
        v = self.v[:6]
        args = (v*.0001,v*100,v*10,v*10,v)
        q = np.zeros((35,6))
        q[:,1] = np.minimum(np.arange(35),18)*-.003
        u = q.copy()
        u[15:,1] -= .2
        _,flags = drive_alarm.demand(q,u,*args)
        stream = response.Event(*args)
        self.assertTrue(flags.any())
        self.assertEqual([stream.observe(a,b) for a,b in zip(q,u)],flags.any(axis=1).tolist())

    def test_forward_window_and_unknown_fault_veto(self):
        loads = np.zeros((220,2))
        loads[[9,10,209,210]] = [[1,80],[1,3],[2,7],[1,90]]
        f = response.force_window(loads,10)
        self.assertEqual(f,dict(peak_N=7.,impulse_Ns=.05,contact_ms=10))
        self.assertRaises(ValueError,response.force_window,loads,21)
        before = dict(events=["collision","tip","traction"],force=f,alarm_ms=50)
        after = dict(events=["collision","acquire"],alarm_ms=50,delivery_ms=45,
                     force=dict(peak_N=7.,impulse_Ns=.04))
        result = response.compare(before,after)
        self.assertTrue(result["eligible"])
        self.assertEqual(result["credit"],0)
        for event in ("tip","traction","wrist_clamp","new_fault"):
            self.assertFalse(response.compare(before,dict(after,events=[event]))["eligible"])
        self.assertFalse(response.compare(before,dict(after,force=f))["eligible"])

    def test_no_run_without_full_remote_gate(self):
        events = dict(collision=100,tip=180,traction=200)
        rows = []
        for i in range(20):
            hit = i<2
            key = study.CASES[i]+"/A" if hit else str(i)
            times = events if hit else {k:None for k in events}
            scores = {k:drive_alarm.score(130 if hit else None,times) for k in drive_alarm.METHODS}
            rows.append(dict(id=key,methods=scores,events_ms=times))
        def panel(data):
            return dict(records=data,summary=drive_alarm.summarize(data))
        self.assertEqual(len(study.eligible(panel(rows))),20)
        self.assertRaises(ValueError,study.eligible,panel(rows[:-1]))
        late = copy.deepcopy(rows)
        late[1]["methods"]["Braked"] = drive_alarm.score(135,events)
        self.assertRaises(ValueError,study.eligible,panel(late))
        rows[2]["methods"]["Braked"] = drive_alarm.score(130,rows[2]["events_ms"])
        self.assertRaises(ValueError,study.eligible,panel(rows))
