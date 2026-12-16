"""The same sampled spike can land either side of a process interval boundary."""
import json
import unittest
from cx.heat_edges import check


class HeatBracketing(unittest.TestCase):
    def test_boundary_and_unmatched_peak(self):
        header = dict(utc=0.,ticks=100,cores={"28":44},throttle={})
        event = dict(t=.201,p=86,active={"28":9},tasks=[["code",654321,654321,28,4,1]],
                     groups=[["code",654321,23]],components={"28":[0,9,0,0]},sensors={"44":51})
        end = dict(end=.42,throttle={},peak=86,cpu_pct=.6,samples=2)
        rows = [header,event,dict(event,t=.401,p=88),end]
        points = [(-.1,60,"run"),(.2013,86,"rest"),(.38,50,"rest"),(.42,55,"run")]
        result = check(rows,points)
        self.assertEqual(result["covered"],2)
        early,late = result["events"]
        self.assertEqual(early["surrounding"][1]["offset_ms"],.3)
        self.assertEqual([r["package_C"] for r in late["surrounding"]],[50,55])
        self.assertEqual(early["peaks"],[dict(cpu=28,core=44,ticks=9,parts=[0,9,0,0])])
        self.assertNotIn("654321",json.dumps(result))
        with self.assertRaises(ValueError):
            check(rows,points[::-1])
