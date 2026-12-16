"""Rebuild the digital scores from archived event clocks without the private drives."""
import json
from pathlib import Path
from unittest import TestCase

from cxsense import drive_alarm

ROOT = Path(__file__).resolve().parents[1]/"cxsense"


class DriveResult(TestCase):
    def test_digital_observation(self):
        panel = json.loads((ROOT/"cxwheel04.json").read_bytes())
        clock = json.loads((ROOT/"cxwheel03.json").read_bytes())
        self.assertEqual(panel["prior"]["clock"],clock["rows_sha256"])
        self.assertEqual(panel["prior"]["fable"],clock["fable"])
        rows = panel["records"]
        self.assertEqual(len(rows),20)
        self.assertEqual(sum(r["samples"] for r in rows),85254)
        self.assertEqual(len({r["words_sha256"] for r in rows}),20)
        for r,prior in zip(rows,clock["records"],strict=True):
            for k in ("id","tape","samples","events_ms"):
                self.assertEqual(r[k],prior[k])
            self.assertEqual(r["original_sha256"],prior["telemetry_sha256"])
            p, = [a for a in prior["phases"] if a["hz"]==200]
            self.assertEqual(p["alarm_ms"],r["methods"]["Proxy"]["alarm_ms"])
            self.assertEqual(set(r["methods"]),set(drive_alarm.METHODS))
            for score in r["methods"].values():
                self.assertEqual(drive_alarm.score(score["alarm_ms"],r["events_ms"]),score)
            axes = r["braked_axes_ms"]
            self.assertEqual(set(axes),set(drive_alarm.AXES))
            for k,group in (("Braked",axes),("Lift",("a lift","b lift"))):
                onset = min((axes[m] for m in group if axes[m] is not None),default=None)
                self.assertEqual(r["methods"][k]["alarm_ms"],onset)
            contacts = r["contacts_ms"]
            self.assertEqual(contacts["reported"],r["events_ms"]["collision"])
            if contacts["reported"] is not None:
                self.assertLessEqual(contacts["first"],contacts["sustained"])
                self.assertEqual(contacts["sustained"]+15,contacts["confirmed"])
                self.assertEqual(max(0,contacts["sustained"]-5),contacts["reported"])
        self.assertEqual(drive_alarm.summarize(rows),panel["summary"])
        self.assertEqual(panel["summary"]["Proxy"]["counts"],{"early":2,"false":18})
