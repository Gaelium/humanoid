"""Public evidence checks for the first two simulated remote holds."""
from pathlib import Path
import json
from unittest import TestCase

from cxsense import response, response_study

ROOT = Path(__file__).resolve().parents[1]/"cxsense"


class Holds(TestCase):
    def test_all_pairs_and_limits(self):
        original = json.loads((ROOT/"cxwheel04.json").read_bytes())
        actions = response_study.eligible(original)
        report = json.loads((ROOT/"cxbrake02.json").read_bytes())
        self.assertEqual(report["prior"]["digital"],original["rows_sha256"])
        self.assertEqual(report["batch"],"cxbrake02")
        data = report["records"]
        self.assertEqual((len(data),len(report["comparisons"])),(8,4))
        self.assertEqual(sum(r["samples"] for r in data.values()),41262)
        self.assertEqual(sum(r["frames"] for r in data.values()),4129)
        self.assertEqual(sum(r["checked_frames"] for r in data.values()),2647)
        for name,r in data.items():
            key,policy = name.rsplit("/",1)
            control = actions[key]
            self.assertEqual(r["original_sha256"],control["tape"])
            self.assertEqual(r["alarm_ms"],control["methods"]["Braked"]["alarm_ms"])
            self.assertEqual((r["matched_ticks"]+9)//10,r["checked_frames"])
            self.assertEqual(r["samples"],control["samples"])
            self.assertEqual((r["samples"]+9)//10,r["frames"])
            self.assertEqual(set(r["event_s"]),set(r["events"]))
            self.assertEqual(r["contacts_ms"],control["contacts_ms"])
            if r["delivery_ms"] is None:
                self.assertEqual(r["matched_ticks"],r["samples"])
                if key.endswith("/S"):
                    self.assertEqual((policy,r["credited"],r["events"]),("Settle",1,[]))
                else:
                    self.assertEqual((policy,r["credited"]),("Original",0))
                continue
            self.assertEqual(r["credited"],0)
            self.assertEqual(r["delivery_ms"],45)
            self.assertEqual(r["matched_ticks"]*5,r["alarm_ms"]+45)
            before = data[key+"/Original"]
            self.assertEqual(r["path"],before["path"])
            score = response.compare(before,r)
            self.assertEqual(report["comparisons"][name],score)
            self.assertFalse(score["eligible"])
            self.assertIn("collision",r["events"])
            self.assertNotIn("traction",r["events"])
            if policy=="Settle":
                self.assertEqual(len(score["new_events"]),4)
                self.assertLess(score["impulse_change_Ns"],0)
                for event in score["new_events"]:
                    self.assertTrue(event.startswith("wrist_"))
                    self.assertAlmostEqual(r["event_s"][event]*1000,r["alarm_ms"]+47)
            else:
                self.assertIn("tip",r["events"])
                self.assertEqual(score["impulse_change_Ns"]>0,key.startswith("plate/"))
        self.assertEqual(report["advance"],{"Freeze":False,"Settle":False})
