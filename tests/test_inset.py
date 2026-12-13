import unittest

from robot import cycle,package
from scripts.cloth_shaft import testpoints
from scripts.inset_trials import cases,OFFSETS
from scripts.stem_trials import cases as unload


class Inset(unittest.TestCase):
    def test_moving_mass(self):
        for c in list(unload())[:6]:
            b,m,*_=cycle.build(c)
            for finger in ("al","ar","bl","br"):
                actual=m.body(finger+"finger").mass[0]
                self.assertAlmostEqual(actual,package.slide_mass(b.d))

    def test_pairs(self):
        ref=list(testpoints())
        starts=list(cases())
        self.assertEqual(len(starts),56)
        self.assertEqual(len({r["matched_case"] for r in starts if "matched_case" in r}),16)
        for mm in OFFSETS:
            part=[r for r in starts if r["inset_mm"]==mm]
            self.assertEqual(len({(r["series"]["plant"],r["layers"],r["opening"]) for r in part}),8)
            for r in part:
                self.assertAlmostEqual(r["center"][0]+.12,mm*.001)
                if "matched_case" in r:
                    self.assertEqual({k:v for k,v in r.items() if k not in ("matched_case","inset_mm")},
                                     ref[r["matched_case"]])
