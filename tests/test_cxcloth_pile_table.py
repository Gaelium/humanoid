"""Verify independent controls and preserve aborted thermal attempts."""
import csv
import json
import unittest

from cxcloth import pile_table as panel


class PublishedPile(unittest.TestCase):
    def test_same_scene_ablation(self):
        data = panel.table(["nodes2","stagger2","aim2","deep2","both2"])
        self.assertEqual((panel.FOLDER/"cxcloth09_r2.csv").read_text(),data)
        rows = list(csv.DictReader(data.splitlines()))
        self.assertEqual([int(r["acquisition_samples_24"]) for r in rows],[0,0,0,24,24])
        self.assertEqual([int(r["carry_paired_6120"]) for r in rows],[0,0,0,551,6120])
        self.assertEqual([r["outcome"] for r in rows],["fail"]*4+["pass"])

    def test_original_and_combined(self):
        data = list(csv.DictReader(panel.table(["nodes2","both2"]).splitlines()))
        self.assertEqual([r["outcome"] for r in data],["fail","pass"])
        self.assertEqual([int(r["carry_paired_6120"]) for r in data],[0,6120])
        self.assertEqual([int(r["hold_paired_1400"]) for r in data],[0,1400])
        self.assertEqual(int(data[1]["continuations"]),3)
        self.assertEqual(float(data[1]["cpu_peak_C"]),97.)
        with self.assertRaises(ValueError):
            panel.table(["both2","both2"])

    def test_reject_changed_clocks_and_provenance(self):
        def data(ext):
            return (panel.FOLDER/("cxcloth09_both2_"+ext)).read_bytes()
        args = ["both2","cxcloth09",data("grip.json"),data("full.json"),json.loads(data("audit.json")),
                list(csv.DictReader(data("full_jobs.csv").decode().splitlines()))]
        panel.check(*args)
        for i,change in ((2,args[2]+b" "),(3,args[3]+b" "),(4,dict(args[4],blocks=171)),
                         (5,args[5][1:]),(5,[dict(args[5][0],gpu_peak_C=85),*args[5][1:]])):
            with self.assertRaises(ValueError):
                panel.check(*args[:i],change,*args[i+1:])
