import csv
import io
from unittest import TestCase

from hardware.cad import backed_check
from robot.ledger import ROOT
from scripts import backed_kit,decay_report as decay,elastic_report as elastic


class ReinforcedTab(TestCase):
    def test_backed(self):
        self.assertEqual(backed_check.source(),(ROOT/"robot/backed_data.py").read_text())
        blanks=list(csv.DictReader(io.StringIO(backed_kit.readings().decode())))
        self.assertEqual(len(blanks),12)
        self.assertTrue(all(not row["cover_clearance_mm"] for row in blanks))

    def test_decision(self):
        tables=elastic.results()
        self.assertEqual(list(map(len,tables)),[144,114,192,4])
        items=list(elastic.summary(tables))
        self.assertEqual(elastic.selection(items),"tab")
        by={t["key"]:t for t in items}
        self.assertTrue(by["taper"]["stable"])
        self.assertFalse(by["taper"]["motion"])
        self.assertLess(by["both"]["stroke"],by["tab"]["stroke"])
        by["tab"]["stable"]=False
        self.assertEqual(elastic.selection(items),"web")
        self.assertIsNone(elastic.selection([by["original"]]))

    def test_each_threshold(self):
        a=dict(drive_mm=.096,outer_norm_mm=.15,modulus_MPa=2000.)
        self.assertTrue(elastic.compare(a,a)["motion"])
        self.assertFalse(elastic.compare(a,dict(a,outer_norm_mm=.20))["motion"])
        self.assertFalse(elastic.compare(a,dict(a,drive_mm=.085))["change"])
        self.assertFalse(elastic.compare(a,dict(a,drive_mm=.1001))["motion"])

    def test_directions(self):
        q=list(decay.static())
        self.assertEqual(len(q),240)
        self.assertEqual(sum(row["virtual"] for row in q),24)
        self.assertTrue(all(row["passes"] for row in q))
        self.assertGreater(max(row["final_mm"] for row in q if not row["virtual"]),2.5)
        self.assertTrue(all(row["virtual"]==(row["x_mm"]==176 and abs(row["z_mm"])==52)
                            for row in q))

    def test_independent_dwell(self):
        a=decay.analytic("holes",0,.05,155.,0.,36.)
        b=decay.analytic("holes",1,.05,155.,0.,36.)
        self.assertEqual(a[0],b[0])
        self.assertGreater(a[0],100.)
        self.assertLess(a[0],150.)
        self.assertEqual(a[1].shape,(960,3))
