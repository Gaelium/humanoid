import unittest

from robot import cycle,package
from scripts.cloth_shaft import testpoints
from scripts.inset_trials import cases,OFFSETS
from scripts.stem_trials import cases as unload


class Inset(unittest.TestCase):
    def test_intermediate_grid(self):
        from scripts.inset_band import cases,DIST
        a=list(cases())
        self.assertEqual(len(a),40)
        self.assertEqual({(c["inset_mm"],c["layers"],c["series"]["plant"]) for c in a},
                         {(d,n,m) for d in DIST for n in (1,2) for m in ("m1","m6")})
        for c in a:
            self.assertAlmostEqual(c["center"][0]+.12,.001*c["inset_mm"])
            self.assertEqual(c["opening"],.022)

    def test_interval_is_not_a_center_point(self):
        from scripts.inset_report import DIST,passing
        rows=[dict(opening_mm=22,inset_mm=d,passed=d in (21,61,120)) for d in DIST]
        self.assertEqual(passing(rows,22),(61,[],[21,61,120]))
        rows[DIST.index(41)]["passed"]=True
        self.assertEqual(passing(rows,22),(41,[61],[21,41,61,120]))
        rows.append(dict(opening_mm=22,inset_mm=61,passed=False))
        self.assertEqual(passing(rows,22),(120,[],[21,41,120]))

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
