from unittest import TestCase
from math import sin
import numpy as np

from robot import early_fit as f,hub_cell,hub_calibration
from scripts.spring_variants import cases


class SpringVariants(TestCase):
    def test_against_original_middle(self):
        source=cases()[9]
        a=hub_calibration.evaluate(source)
        b=f.evaluate(source)
        self.assertEqual(source["second"],"080B02")
        np.testing.assert_allclose(b["radii_mm"],[14.55,17.9])
        self.assertEqual(a["extension_mm"],b["travel_mm"])
        self.assertAlmostEqual(b["slack_um"],a["smallest_um"])
        self.assertEqual(a["control"]["passed"],b["uncalibrated"])
        self.assertEqual([k["passed"] for k in a["bounds"]],b["acceptable"])

    def test_same_radii_different_pickup(self):
        a,b=cases()[9],cases()[12]
        d=hub_cell.combinations()
        old=hub_cell.Cell(a,d)
        now=f.Physical(b,d)
        np.testing.assert_array_equal(old.r,now.r)
        np.testing.assert_allclose(old.gap[:,0],now.gap[:,0])
        np.testing.assert_allclose(old.reaction(.95),now.reaction(.95))
        self.assertTrue(np.all(now.reaction(1.4)>old.reaction(1.4)))
        self.assertTrue(np.all(now.inverse(36.)<old.inverse(36.)))

    def test_coil_clearance_is_not_force_equivalence(self):
        for c in cases()[12:15]:
            v=f.evaluate(c)
            radius=v["radii_mm"][1]+.05
            penetration=radius*(sin((c["stop"]+.05)/10.)-sin((1.195-.025)/10.))
            self.assertAlmostEqual(v["coil_mm"],(8.-4.95)-penetration)
            self.assertEqual(bool(v["misses"]["coil"]),v["coil_mm"]<=0.)
            self.assertGreaterEqual(v["acceptable"][2],v["acceptable"][3])

    def test_candidate_count_and_laws(self):
        by_name={c["profile"]:f.law(c) for c in cases()}
        self.assertEqual(len(cases()),27)
        self.assertEqual(by_name["gap"],by_name["retune"])
        self.assertGreater(by_name["middle"].travel(31.5),by_name["gap"].travel(31.5))
        with self.assertRaises(ValueError):
            f.radii(dict(cases()[0],profile="unknown"))

class ScaleTests(TestCase):
    def test_original_interpolation_equivalence(self):
        from robot.cell_scale import Reference,REQUESTS
        from robot.run import clean
        c=cases()[14]
        m=f.evaluate(c,Reference("original"))
        ramp=m.pop("ramp")
        self.assertEqual(len(REQUESTS),610)
        self.assertEqual(clean(f.evaluate(c)),clean(m))
        self.assertLess(min(ramp["spacing_um"]),0.)

    def test_indexed_ramp(self):
        from robot.cell_scale import Reference,REQUESTS
        c=cases()[14]
        g=f.Physical(c,hub_cell.combinations())
        ref=Reference("wide")
        low,high=ref.readings(g)
        table=ref.sweep(g,low,high)["ramp"]
        self.assertTrue(set(hub_cell.STOPS).issubset(set(REQUESTS)))
        for q in (1.07,2.3,2.8,4.4,10.,20.,31.5):
            a=np.array([np.interp(q,ref.knots,s) for s in low])
            b=np.array([np.interp(q,ref.knots,s) for s in high])
            np.testing.assert_allclose(table["envelope_N"][list(REQUESTS).index(q)],
                                       [min(g.reaction(a-.025)),max(g.reaction(b+.025))])
        with self.assertRaises(AssertionError):
            ref.interpolate(low,high,[.4])
