"""Public synthetic inputs only. No reads from the owner's intake directory."""
import csv
from decimal import Decimal
import io
import unittest

from cxreal import records as intake
from cxreal.sheets import blanks,csv_data


class Intake(unittest.TestCase):
    def test_link_whole_capture_groups_before_scoring(self):
        header = blanks()["groups.csv"]
        first = header+"s1,a1,box,fit,K1,\ns1,a2,cup,fit,K1,\ns2,b1,cup,fit,K1,\n"
        held = "s3,c1,jug,validation,K1,\ns4,d1,plate,final,K1,\n"
        self.assertEqual(intake.split_groups(first)["independent"],1)
        self.assertTrue(intake.split_groups(first)["pilot_only"])
        complete = intake.split_groups(first+held)
        self.assertEqual(complete["groups"],dict(fit=1,pilot=0,validation=1,final=1))
        self.assertFalse(complete["pilot_only"])
        for row in ("s2,e1,towel,final,K2,","s3,a2,shoe,validation,K1,",
                    "s4,k1,box,validation,K1,","s4,k1,cup,pilot,K5,",
                    "s4,k1,,fit,K1,","s4,k1,cup,fit,K1","s4,k1,cup,fit,K1,,"):
            with self.assertRaises(ValueError):
                intake.split_groups(first+row)

    def test_no_default_measurements(self):
        data = blanks()["K3.csv"]
        empty = intake.kitchen(data)
        self.assertTrue(all(x["relation"]=="missing_repeat" for x in empty.values()))
        table = list(csv.reader(io.StringIO(data)))
        table[3][3:6] = ["350","347",""]
        table[4][3:6] = ["214","216","2"]
        out = intake.kitchen(csv_data(table[0],table[1:]))
        self.assertEqual(out["clearance"],dict(spread=3,interval=None,relation="missing_uncertainty"))
        self.assertEqual(out["projection"],dict(spread=2,interval=(212,218),relation="overlaps_boundary"))
        table[4][2] = "different edge"
        with self.assertRaises(ValueError):
            intake.kitchen(csv_data(table[0],table[1:]))

    def test_brackets_and_format(self):
        self.assertEqual(intake.metric("-2.50",signed=True),Decimal("-2.5"))
        self.assertEqual(intake.bracket(220,222,3,(217,349))["relation"],"inside")
        self.assertEqual(intake.bracket(201,202,1,(217,349))["relation"],"outside")
        self.assertEqual(intake.bracket(220,220,4,(217,349))["relation"],"overlaps_boundary")
        for text in ("-2","NaN","1e8","=sum(B1)","0.6 m","inf","1,200","-inf"):
            with self.assertRaises(ValueError):
                intake.metric(text)
        with self.assertRaises(ValueError):
            intake.local("../K3.csv")
