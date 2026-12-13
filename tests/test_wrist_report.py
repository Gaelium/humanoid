import copy
import unittest

from scripts.wrist_report import checked,observations,groups,INPUTS


class RecordedLoad(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.g=groups(INPUTS)

    def test_consistent_with_earlier_motions(self):
        rows=observations(self.g)
        self.assertEqual(len(rows),216)
        self.assertEqual(sum(r["count"] for r in rows),38_923_200)
        hot=[r for r in rows if r["clipped_ms"]>0.]
        self.assertEqual(len(hot),24)
        self.assertTrue(all(h["axis"]=="bpitch" and h["first_phase"]=="Park" for h in hot))
        self.assertTrue(all(h["previous"]==0 and h["installed"]>0 for h in hot))
        self.assertTrue(all(h["task_pass"] and not h["passed"] for h in rows))
        self.assertFalse(any("wrist_equal" in h["events"] for h in rows))
        self.assertTrue(all("wrist_split" in h["events"] for h in rows))

    def test_metrics_and_event_guard(self):
        a,b=self.g["wristlimit"][0],self.g["reachtools"][48]
        for modified in ("assets","event","drift"):
            clone=copy.deepcopy(a)
            if modified=="assets":
                clone["assets_sha256"]=b["code_sha256"]
            elif modified=="event":
                clone["event_s"]["park"]=37.
            else:
                clone["metrics"]["slip_mm"]+=.01
            with self.assertRaises(AssertionError):
                list(checked(clone,b))
