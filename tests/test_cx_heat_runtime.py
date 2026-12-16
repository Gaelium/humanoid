"""Scheduler time with representative task roles and no public identifiers."""
import json
from types import SimpleNamespace
from unittest import TestCase

from cx import heat_runtime as probe, heat_runtime_report as report


class Timing(TestCase):
    def setUp(self):
        self.logs = [
            dict(cores={"10":20,"28":44},schema=1,hz=100,throttle={"20":1},seconds=1),
            dict(refresh=.01),
            dict(t0=.05,t1=.051,t2=.25,t3=.251,ticks=[["code",123456,40],["python",987654,9]],
                 lanes={"10":[15,0,1,0],"28":[0,9,1,0]},
                 used=[["code",123456,123459,"foreground pool",10,True,90000000]]),
            dict(t0=.25,t1=.251,t2=.45,t3=.451,ticks=[["code",123456,2]],lanes={},used=[]),
            dict(elapsed_s=.5,cpu_pct=.55,samples=3,throttle={"20":1})]
        self.entries = [(0.,60.,"run"),(.2,86.,"rest"),(.25,85.,"rest"),
                        (.4,56.,"run"),(.5,60.,"run")]

    def test_editor_and_pool_without_ids(self):
        data = report.summarize(self.logs,self.entries)
        self.assertEqual((data["hot_samples"],data["linked"]),(2,1))
        self.assertEqual(data["burst"]["roles_ms"],{"foreground pool":90.})
        self.assertEqual(data["burst"]["editor_total_ms"],400)
        self.assertEqual(data["burst"]["ge76_intervals"],1)
        self.assertEqual(data["ordinary"]["ge76_intervals"],0)
        self.assertEqual(data["burst"]["warm_editor_last_lanes"][0]["ms"],90.)
        event, = data["events"]
        self.assertTrue(event["threads"][0]["migrated"])
        self.assertEqual(event["busiest"][0]["core"],20)
        self.assertEqual(event["prior_state"],"run")
        self.assertNotIn("12345",json.dumps(data))
        self.assertNotIn("987654",json.dumps(data))

    def test_abort_on_cost_throttle_and_missing_or_repeated_samples(self):
        for update in (dict(cpu_pct=1.3),dict(throttle={"20":2}),dict(samples=9)):
            logs = self.logs[:-1]+[dict(self.logs[-1],**update)]
            self.assertRaises(ValueError,report.summarize,logs,self.entries)
        self.assertRaises(ValueError,report.summarize,self.logs,self.entries+self.entries)

    def test_threads_of_active_groups_only_and_bounded_pool(self):
        tasks = SimpleNamespace(watch={(1,123,3)},ranked={(1,k,3) for k in range(1,124)}
                                | {(2,2,4),(3,3,5)})
        groups = SimpleNamespace(watch={(1,3,"code"):1,(2,4,"python"):2})
        ids = probe.choose(groups,tasks)
        self.assertEqual(len(ids),probe.LIMIT)
        self.assertIn((1,123,3),ids)
        self.assertIn((2,2,4),ids)
        self.assertNotIn((3,3,5),ids)
        self.assertEqual(probe.role(b"85 (ThreadPoolForeg) S",False),"foreground pool")
        self.assertEqual(probe.role(b"95 (private) R",False),"other thread")
