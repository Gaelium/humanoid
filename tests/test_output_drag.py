from itertools import product
import unittest
import numpy as np

from robot import shaft_drag as s,garment_path
from robot.fingers import tips
from scripts import garment_drag as gd,cut_checks,drop_controls as drops,lift_trials


class Passive(unittest.TestCase):
    def test_conservation(self):
        for k,t in product(("201","301"),(-1,0,1)):
            p=s.table(dict(series={},output_drag=dict(curve=k,tolerance=t)))
            self.assertTrue(np.all(np.diff(p,axis=0)>0.))
            expected=(1. if k=="201" else 1.5)*(1.+t*s.SPREAD[k])
            self.assertAlmostEqual(p[3,1],expected)
            self.assertAlmostEqual(p[3,0]*60.,.20*np.pi*2)
            for sign,y in product((-1,1),np.linspace(0.,.085,11)):
                v,f=s.scalar(sign*y,.004,p)
                self.assertAlmostEqual(abs(v)+.004*f,y)
                self.assertGreaterEqual(v*sign,0.)
                self.assertGreaterEqual(f,0.)
                self.assertAlmostEqual(f*abs(v)*2.,(abs(v)/.010)*(f*.020))

    def test_models(self):
        for x in (dict(curve="201",tolerance=2),dict(curve="221",tolerance=1),
                  dict(curve="301",tolerance=0,brake_force=-2.)):
            with self.assertRaises(ValueError):
                s.table(dict(series={},output_drag=x))
        with self.assertRaises(ValueError):
            s.table(dict(output_drag=dict(curve="301",tolerance=0)))
        self.assertEqual(s.table({}).shape,(1,2))

    def test_nominal(self):
        z=list(gd.cases())
        base=cut_checks.slow()
        self.assertEqual(len(z),24)
        self.assertEqual([v for i,v in z[:4]],[base[i] for i in cut_checks.NOMINAL])
        for i,c in z:
            self.assertTrue(c["speed_gate"])
            self.assertEqual(tips(c),tips(base[i]))
            self.assertEqual(c["series"],base[i]["series"])
            self.assertEqual(len(s.table(c)),7 if "output_drag" in c else 1)
        self.assertTrue(all(garment_path.check(c)["feasible"] for _,c in z[:4]))

    def test_drop_changes(self):
        z=list(drops.controls())
        self.assertEqual(len(z),22)
        a=list(lift_trials.cases())
        for name,i,c in z:
            self.assertEqual(c["series"],a[i]["series"])
            self.assertEqual(c["wait_case"],a[i]["wait_case"])
            for tip in tips(c):
                self.assertEqual(tip.half[0],.008)
                self.assertFalse(tip.drive)
                if name in drops.CYLINDER or name=="fillet_grip" or name=="both":
                    self.assertEqual((tip.kz,tip.mu),(950.,1.10))
