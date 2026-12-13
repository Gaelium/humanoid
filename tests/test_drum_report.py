from copy import deepcopy
import json
from unittest import TestCase

from scripts import drop_cut,drum_report


class FreeDrop(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.g=drop_cut.groups(drop_cut.INPUTS)
        cls.cut=json.loads(drop_cut.END.read_text())

    def test_reconstruct(self):
        a=drum_report.results(self.g)
        self.assertEqual([q["case"] for q in a if not q["passed"]],[7])
        self.assertGreater(a[-1]["drift_mm"],12.)
        self.assertLess(a[-2]["drift_mm"],12.)
        self.assertEqual(a[-1]["source"],a[-2]["source"])
        self.assertTrue(all(q["coverage"]>.9998 for q in a))
        self.assertEqual([q["extra_samples"] for q in a],[48000]*4+[96000]*4)
        c=deepcopy(self.g)
        c["drumload"][-1]["metrics"]["wait_contact_N"]=.002
        with self.assertRaises(AssertionError):
            drum_report.results(c)

    def test_all_frames(self):
        drop_cut.check(self.cut,self.g)
        self.assertEqual(self.cut["frames"],1348)
        self.assertEqual(self.cut["seconds"],67.4)
        self.assertTrue(all(q["state_equal"] and q["metrics_equal"] for q in self.cut["clips"]))
        c=deepcopy(self.g)
        c["waitfilm"][0]["metrics"]["state_sha256"]="d"*64
        with self.assertRaises(AssertionError):
            drop_cut.check(self.cut,c)
        moved=deepcopy(self.cut)
        moved["clips"][2]["cut_s"][0]-=.05
        with self.assertRaises(AssertionError):
            drop_cut.check(moved,self.g)
