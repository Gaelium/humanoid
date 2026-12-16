from unittest import TestCase
from cx.heat_work import activity, inspect_interval, phase, preceding


class Work(TestCase):
    def test_previous_action_and_rest_duration(self):
        rows = [dict(s=(i+1)*.25,cpu=t,utc=str(i),core_worker=49.,temp=45,state=state,
                     foreign=0,locked=0)
                for i,(t,state) in enumerate([(61,"run"),(86,"rest"),(89,"rest")]+
                        [(50,"rest")]*6+[(85,"run"),(55,"rest")])]
        r = phase(rows)
        self.assertEqual(len(r["episodes"]),2)
        self.assertEqual(r["episodes"][0]["first_phase"],"runnable")
        self.assertEqual(r["episodes"][0]["readings"],2)
        self.assertEqual(r["episodes"][0]["peak_C"],89)
        self.assertEqual(r["episodes"][1]["rest_before_s"],2.)
        self.assertEqual(r["episodes"][1]["first_phase"],"resting")
        self.assertEqual([v["high"] for v in r["phases"].values()],[1,1,1])
        rows[-1]["state"] = "abort"
        with self.assertRaises(ValueError):
            phase(rows)
        self.assertEqual(phase(rows,aborted=True),r)
        rows[-2]["state"] = "abort"
        with self.assertRaises(ValueError):
            phase(rows,aborted=True)
        with self.assertRaises(ValueError):
            phase(rows[:3],aborted=True)

    def test_clipped_interval_never_assigns_process_totals_to_a_lane(self):
        item = dict(lanes={"10":[5,0,1,0]},ticks=[("code",111,8),("code",222,2)],
                    used=[("code",111,333,"leader",10,True,2600000)])
        trace = [dict(hz=100),dict(item,t0=.8,t2=1.,t3=1.01),
                 dict(item,t0=1.,t2=1.2,t3=1.21),dict(item,t0=1.2,t2=1.4,t3=1.41)]
        guard = [dict(utc="1970-01-01T00:00:01.200+00:00",cpu=68,core_worker=49,temp=44,state="rest")]
        r = inspect_interval(trace,guard,1.4,.5)
        self.assertEqual((r["covered_s"],r["processes"]),(.2,{"code":10}))
        self.assertEqual(r["cpu_ticks"][10],[5,0,1,0])
        self.assertEqual(r["threads"],[dict(process="code",role="leader",last_cpu=10,moved=True,ms=2.6)])
        with self.assertRaises(ValueError):
            inspect_interval(trace,guard,1.1,.05)

    def test_prior_only_comparable_groups_and_no_overlapping_intervals(self):
        trace = [dict(t0=t/4,t2=(t+1)/4,lanes={"10":[1,0,0,0],"11":[0,0,2,0]},
                      ticks=[("code",1 if t<2 else 2,t),("python",4,1)]) for t in range(12)]
        stats = preceding(trace,trace[8:10])
        self.assertEqual((stats["count"],stats["bins"]),(3,2))
        self.assertEqual(stats["ticks_per_s"]["code"],
                         dict(current=34.,median=18.,peak=26.,at_least_current=0))
        self.assertEqual(stats["ticks_per_s"]["physical_20"]["median"],12.)
        self.assertEqual(stats["ticks_per_s"]["worker_lane"]["at_least_current"],3)
        self.assertIsNone(preceding(trace,trace[1:3]))
        self.assertIsNone(preceding(trace,trace[2:4]))
        self.assertIsNone(preceding(trace,[trace[7],trace[9]]))
        self.assertRaises(ValueError,phase,[],aborted=True)

    def test_only_measured_time(self):
        trace = [dict(hz=100,cores={"28":44}),dict(t0=0.,t2=.2,t3=.201,lanes={"28":[0,1,0,0]}),
                 dict(refresh=.3),dict(t0=1.,t2=1.2,t3=1.201,lanes={"10":[12,0,0,0]}),{}]
        r = activity(trace)
        self.assertEqual(r["busy_pct"],2.5)
        self.assertEqual(r["physical_core"],44)
        self.assertEqual(r["seconds"],.4)
        self.assertEqual(activity(trace,until=1.2)["busy_pct"],5.)
