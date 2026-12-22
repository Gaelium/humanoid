"""Only measured planning time may differ after a new bar observation."""
from copy import deepcopy
import json
import unittest

from cx import bar_transfer as bar
from cx.reference import ROOT,sha


class BarTransfer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        raw = (ROOT/"cx/results/cxorder04_comparison.json").read_bytes()
        if sha(raw) != bar.DIGEST:
            raise ValueError("Unrecognized grasp comparison")
        cls.row = json.loads(raw)["rows"][-1]

    def test_registered_controls(self):
        self.assertEqual(self.row["name"],"novel")
        self.assertEqual(self.row["verified_triples"],27170)
        self.assertEqual(self.row["clearance"]["calls"],806)
        self.assertEqual(self.row["scan"]["near"],26491)
        for kind in ("plan","original"):
            record = self.row[kind].copy()
            self.assertIs(record.pop("feasible"),True)
            bar.exact(dict(record,cpu_s=1.5,wall_s=14.),self.row[kind])
        self.assertEqual(self.row["plan"]["command"],self.row["original"]["command"])
        with self.assertRaises(RuntimeError):
            bar.exact(self.row["plan"],self.row["original"])

    def test_exact_proposal(self):
        ref = self.row["plan"]
        for key in ("calls","physical","candidates","duration","force_N","gap_m","screen_mm"):
            with self.subTest(key=key), self.assertRaises(RuntimeError):
                bar.exact(dict(ref,**{key:ref[key]+1.e-7}),ref)
        for change in (dict(feasible=False),dict(machine="other"),dict(input_sha256="old"),
                       dict(command="substitution"),dict(cpu_s=float("nan")),dict(wall_s=0.)):
            with self.subTest(change=change), self.assertRaises(RuntimeError):
                bar.exact(dict(ref,**change),ref)
        for group,key,value in (("cache","line_hits",0),("brief","camera_mount","left")):
            changed = deepcopy(ref)
            changed[group][key] = value
            with self.assertRaises(RuntimeError):
                bar.exact(changed,ref)
