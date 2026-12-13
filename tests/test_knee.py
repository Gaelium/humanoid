"""Registration, stiffness and material-domain invariants."""
import unittest

from robot.series import SPRINGS,Spec
from scripts.knee_trials import sweep,choose,option,verify_cases
from scripts.sites_report import compare,domain


class Knee(unittest.TestCase):
    def test_stroke_and_inverse(self):
        for name in ("staged","long","middle","firm"):
            k=SPRINGS[name]
            for load in (0.,2.3,-2.3,k.dead*k.k,20.,36.,-36.):
                self.assertAlmostEqual(k.effort(k.travel(load),0.),-load)
        self.assertAlmostEqual(SPRINGS["middle"].travel(36.),.002625)
        self.assertLess(SPRINGS["middle"].travel(2.3),.0015)
        self.assertGreater(SPRINGS["staged"].travel(2.3),.0011)
        with self.assertRaises(ValueError):
            Spec("m1","middle",scale_um=50)

    def test_earlier_secondary_contact(self):
        from scripts.release_return import sticks,stops
        a,b=SPRINGS["middle"],SPRINGS["early"]
        for f in (1.07,2.30,-2.30):
            self.assertEqual(a.travel(f),b.travel(f))
        self.assertAlmostEqual(b.travel(31.5)*1000,2.153333333)
        self.assertAlmostEqual(a.travel(31.5)*1000,2.475)
        self.assertEqual(len(list(stops())),48)
        self.assertEqual(len(list(sticks())),48)

    def test_registered_selection(self):
        results=[]
        for c in sweep():
            err={"staged":.13,"middle":.07,"long":.12,"firm":.08}[option(c)[0]]
            if option(c)[1]==25:
                err=.01
            metrics={s:{"seat_N":c["pulse"]*(1.+err)} for s in ("native","warp")}
            results.append(dict(initial=c,outcome="pass",metrics=metrics))
        self.assertEqual(len(results),64)
        self.assertEqual(choose(results),("middle",100))
        self.assertEqual(len(list(verify_cases(choose(results)))),80)
        with self.assertRaises(ValueError):
            choose(results[:-1])
        for r in results:
            r.update(outcome="fail")
        with self.assertRaises(ValueError):
            choose(results)

    def test_shared_lattice(self):
        self.assertEqual(domain([0,1,73,74,146,148],2),{0,146,148})
        def row(ids,step):
            patch={"sites":[[i,100] for i in ids],"count":len(ids)}
            patch.update({k:(.1 if ids else None) for k in
                          ("simultaneous_mm","individual_mm","peak_mm")})
            patch={"loaded":[{"pad":patch}],"near":patch,"spacing_mm":step}
            return dict(id="a",case=0,initial={"matched_case":16},metrics={"material_patch":patch})
        a=row([0,146],5.)
        b=row([0,1,73,74,146],2.5)
        self.assertEqual(compare(a,b,"left")["jaccard"],1.)
        self.assertAlmostEqual(compare(a,b,"near")["jaccard"],.4)
        blank=row([],5.)
        self.assertIsNone(compare(blank,blank,"near")["jaccard"])
        self.assertIsNone(compare(blank,a,"left")["delta_mm"])
