import unittest

import numpy as np

from robot.instruments import loop
from robot.wrist_load import on_path
from scripts.wrist_report import BUILDER
from scripts.drive_transfer import bases,command,trials,REUSE


class ToolMatrix(unittest.TestCase):
    def test_full_match(self):
        old=bases()
        rows=[c for group in trials() for c in group]
        self.assertEqual(sorted([r["matched_case"] for r in rows]+list(REUSE)),list(range(240)))
        for r in rows:
            i=r["matched_case"]
            self.assertEqual(command(old[i]),r)
            for k,x in old[i].items():
                if k!="tempo":
                    self.assertEqual(r[k],x)
            if r["task"]=="floor":
                self.assertAlmostEqual(r["tempo"]/old[i]["tempo"],1.4)
            if r["model"]=="cycle":
                self.assertEqual(r["lip"],.028)
            self.assertTrue(r["wrist_clock"]==dict(period=.005,feedback="counts"))

    def test_resets(self):
        for row in bases().values():
            c=command(row)
            b,m,v,*_=BUILDER[c["model"]](c)
            servo=loop(b,m,v,c)
            self.assertEqual(len(servo.ids),12)
            a=on_path(servo,c,1,lambda t:"start")
            self.assertEqual(a.drive.every,20)
            self.assertEqual(len(a.names),6)
            np.testing.assert_array_equal(v.ctrl[a.ids],np.zeros(6))
            q=v.qpos[servo.q][servo.wrist_index]
            self.assertTrue((q>=servo.qmin[servo.wrist_index]).all())
            self.assertTrue((q<=servo.qmax[servo.wrist_index]).all())
