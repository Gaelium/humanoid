"""Bound process and sensor attributions to the actual observations."""
import io
import json
import unittest
from unittest.mock import patch

from cx.heat_delta import States, summarize
from cx.heat_cohort import cohort
from cx.heat_probe import ProcessTicks


def sample(p, t, moved=0):
    work = 16 if p>=85 else 1
    return dict(t=t, p=p, tasks=[["code",34568,34569,7,3,moved],["python",56789,56789,28,7,0]],
                active={"7":3,"28":7,"9":work},groups=[["python",56789,7],["code",34568,work]],
                sensors={"12":p,"44":56})


def trace():
    return [dict(cores={"7":12,"28":44},utc=100.,ticks=100,throttle={"44":2}),
            sample(65,100.075),sample(62,102.0),sample(88,102.075,1),
            sample(85,102.15,1),dict(end=102.16,seconds=2.16,cpu_pct=.7,throttle={"44":2})]


class Bursts(unittest.TestCase):
    def test_rates_retain_cold_bursts_and_unobserved_intervals(self):
        raw = trace()
        raw[-1]["samples"] = 4
        raw[1]["groups"][1][2] = 16
        raw[4]["groups"] = []
        summary = cohort([raw])
        self.assertEqual(summary["label"],"code")
        row, = summary["observations"]
        self.assertEqual((row["total_hot"],row["n"],row["coverage"]),(2,4,2))
        self.assertEqual(row["at_least_two_lanes"]["hot"],1)
        self.assertEqual(row["at_least_two_lanes"]["cool"],1)
        self.assertNotIn("34568",json.dumps(summary))
        with self.assertRaises(ValueError):
            cohort([raw,raw])

    def test_cpu_and_device_windows_are_distinct(self):
        states = [(99.98,"run"),(104.98,"rest")]
        self.assertEqual(States(states,.16).at(103),"outside")
        self.assertEqual(States(states,5.2).at(103),"run")
        self.assertEqual(States(states,5.2).at(105),"outside")
        with self.assertRaises(ValueError):
            States(states[::-1],5.2)

    def test_process_not_assigned_to_migrated_thread(self):
        state = States([(99.98,"run"),(102.06,"rest"),(104.98,"rest")],5.2)
        data = summarize(trace(),state)
        burst, = data["episodes"]
        self.assertEqual((burst["start"],burst["end"]),("run","rest"))
        self.assertEqual(burst["stationary"],[["python",28,44,7]])
        self.assertEqual(burst["measured_core_C"],{"12":88,"44":56})
        self.assertEqual(data["excess"]["code"]["median_ticks"],15)
        self.assertEqual(data["excess"]["python"]["median_ticks"],0)
        for pid in ("34568","34569","56789"):
            self.assertNotIn(pid,json.dumps(data))

    def test_incomparable_watch_or_load(self):
        states = States([(99.98,"run"),(104.98,"rest")],5.2)
        for key,value in (("groups",[["code",9999,1]]),("active",{"7":5})):
            raw = trace()
            raw[1][key]=value
            data = summarize(raw,states)
            self.assertEqual(data["matched"],0)
            self.assertEqual(data["episodes"][0]["n"],2)
        with self.assertRaises(ValueError):
            summarize(trace()[:-1],states)

    def test_counter_reuse_rejected_and_handles_bounded(self):
        tasks = ProcessTicks()
        raw = ("42 (code) S "+"0 "*10+"8 2 "+"0 "*6+"1980 "+"0 "*17).encode()
        with patch("builtins.open",side_effect=lambda *a,**kw:io.BytesIO(raw)):
            tasks.select([str(i) for i in range(10)],{(str(i),1980):5 for i in range(1,10)})
            self.assertEqual(len(tasks.watch),7)
            with patch("os.pread",return_value=raw.replace(b"1980",b"1981")):
                self.assertEqual(tasks.update(),[])
            self.assertEqual(len(tasks.watch),0)
            tasks.close()
