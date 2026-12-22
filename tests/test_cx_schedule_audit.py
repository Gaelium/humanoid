from unittest import TestCase

from cx import schedule_audit as timing


class SchedulingEvidence(TestCase):
    def test_historical_window_needs_complete_idle_tail_and_all_limits(self):
        rows = [dict(t=float(i),utc=float(i),package=52.,worker=50.,paused=int(i > 260),off=.4)
                for i in range(360)]
        t = [r["t"] for r in rows]
        def eligible(prev=260.,end=355):
            return timing.window(rows,t,prev,end)
        self.assertTrue(eligible()["measured_eligible"])
        self.assertFalse(eligible(259.)["measured_eligible"])
        self.assertIsNone(eligible(end=300))
        self.assertIsNone(eligible(220.))
        rows[98]["worker"] = 69.
        self.assertFalse(eligible()["measured_eligible"])
        rows[98]["worker"] = 50.
        for r in rows[30:50]:
            r["package"] = 66.
        self.assertFalse(eligible()["measured_eligible"])

    def test_no_saving_at_new_session_or_after_failed_gate(self):
        row = dict(name="v",entry_s=300.1,worker_s=80.,cpu_s=9.,
                   active=dict(run_s=10.,peak_C=70.,worker_C=60.,p95_C=58.))
        earlier = dict(measured_eligible=True,after_s=60.2)
        group = dict(rows=[dict(row,earlier=None,first=True),dict(row,earlier=earlier,first=False),
                           dict(row,first=False,earlier=dict(earlier,measured_eligible=False))],tail_s=.2)
        x = timing.costs([group])
        self.assertEqual((x["tested"],x["eligible"]),(2,1))
        self.assertAlmostEqual(x["earlier_opportunity_s"],239.9)
        self.assertAlmostEqual(x["supervised_s"],1140.5)
        self.assertEqual(x["model_1_to_5_s"],54.)
