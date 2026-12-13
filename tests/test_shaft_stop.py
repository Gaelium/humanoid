import unittest
import numpy as np

from robot import shaft_stop as shaft
from scripts.blocked_shaft import intervals,compressions


class Stop(unittest.TestCase):
    def test_window(self):
        trials=list(intervals())
        self.assertEqual(len(trials),45)
        for c in trials:
            m,events=shaft.settings(c)
            self.assertEqual(bool(events),m["best_error"]+1.e-14<c["error"])
            if not events:
                self.assertGreaterEqual(m["worst_pad_N"]+1.e-12,c["load_N"])
                self.assertLessEqual(m["peak_spring_N"],36.+1.e-12)
        m,flags=shaft.settings(dict(load_N=31.5,eta=.82,error=0.))
        self.assertEqual(flags,["window"])
        self.assertGreater(m["required_Nm"],.72)

    def test_motor_dry(self):
        v=np.linspace(0.,3.8,401)
        for m in shaft.MOTORS.values():
            for a,b in ((-1.2,-.5),(.25,-.4),(.53,-.45),(.5,-.5),(0.,-.8)):
                x=np.full_like(v,a)
                y=np.full_like(v,b)
                force=shaft.dry(m,x,y,v)
                np.testing.assert_allclose(force,[m.dry(a,b,r) for r in v],atol=2.e-14,rtol=0.)

    def test_integral(self):
        c=next(compressions())
        g=shaft.Physical(c,shaft.combinations())
        q0=np.linspace(.061,.199,128)
        q1=q0+.05
        known=np.zeros_like(q0)
        # Gaussian quadrature on smooth subintervals divided at the second pickup.
        nodes,weights=np.polynomial.legendre.leggauss(9)
        q=np.clip(g.start[:,1]/10.,q0,q1)
        for a,b in ((q0,q),(q,q1)):
            for t,s in zip(nodes,weights,strict=True):
                known+=s*shaft.R*(b-a)*g.reaction(5.*(a+b+t*(b-a)))
        analytic=sum(shaft.integral(g,q0,q1))
        np.testing.assert_allclose(analytic,known,atol=1.e-14,rtol=0.)
        self.assertGreater(min(analytic),0.)

    def test_coast_and_release(self):
        z=list(compressions())
        self.assertEqual(len(z),256)
        m,flags=shaft.evaluate(z[0])
        self.assertIn("task",flags)
        self.assertLess(m["error_uJ"],1.)
        self.assertEqual(m["changed"],0)
        self.assertAlmostEqual(m["start_mJ"],sum(m["energy_mJ"].values()),places=4)
        soft,flags=shaft.evaluate(z[6])
        self.assertFalse(flags)
        self.assertLess(soft["maximum_extra_mm"],m["maximum_extra_mm"])
        self.assertEqual(soft["energy_mJ"]["motor_drag"],0.)
        hard,flags=shaft.evaluate(z[248])
        self.assertIn("hard_contact",flags)
        self.assertIsNone(hard["bounded_peak_N"])
        self.assertGreater(hard["maximum_impact_mJ"],0.)
        self.assertLess(hard["error_uJ"],1.)
