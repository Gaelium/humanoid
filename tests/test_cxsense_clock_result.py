"""Rebuild the phase clocks and budgets from the public record."""
import json
from pathlib import Path
from unittest import TestCase

from cxsense import alarm_clock as clock

ROOT = Path(__file__).resolve().parents[1]/"cxsense"


class PublishedClock(TestCase):
    def test_all_recordings_and_offset_rules(self):
        panel = json.loads((ROOT/"cxwheel03.json").read_bytes())
        control = json.loads((ROOT/"cxwheel02.json").read_bytes())
        original = {r["tape"]:r for r in control["recordings"]}
        rows = panel["records"]
        self.assertEqual(len(rows),20)
        self.assertEqual(sum(r["samples"] for r in rows),85254)
        self.assertEqual(sum(r["checked"] for r in rows),8534)
        for r in rows:
            prior = original.pop(r["tape"])
            self.assertEqual(prior["request"]+"/"+prior["mode"],r["id"])
            self.assertEqual(len(r["phases"]),22)
            decisions = {(200//p["hz"],p["offset_ms"]//5):p["alarm_ms"] for p in r["phases"]}
            times = {k:ms/1000 for k,ms in r["events_ms"].items() if ms is not None}
            self.assertEqual(clock.score(decisions,times),r["phases"])
            self.assertEqual(decisions[10,0],clock.millis(prior,"alarm_s"))
        self.assertFalse(original)
        for k,v in clock.summary(rows).items():
            self.assertEqual(panel[k],v)
        self.assertEqual(panel["slowest_eligible_hz"],{"local":None,"remote":None})
        self.assertEqual(panel["hz"]["200"]["counts"],{"early":2,"false":18})
        self.assertEqual(panel["hz"]["20"]["max_delay_ms"],730)
