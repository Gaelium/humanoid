"""Static energy, chirality of friction and bounds of the cartridge."""
from unittest import TestCase
import numpy as np

from robot.hub_cell import Cell,PITCH,combinations
from robot.hub_calibration import KNOTS,evaluate,measured,interpolate
from scripts.hub_trials import cases


class HubTests(TestCase):
    def test_passive_work(self):
        x=Cell(cases()[22],np.zeros((1,7)))
        def energy(q):
            return .5*np.sum(x.k*x.stroke(q)**2)
        for at in (.01,.05,.7,1.45,1.75,2.6,2.91):
            step=1.e-6
            f=(energy(at+step)-energy(at-step))/(4*step)
            self.assertAlmostEqual(f,x.reaction(at)[0],places=6)
        self.assertEqual(PITCH,10.)

    def test_inverse_and_both_friction_senses(self):
        x=Cell(cases()[22],combinations())
        for n in (1.07,2.3,20.,31.5,36.):
            at=x.inverse(n)
            np.testing.assert_allclose(x.reaction(at),n,atol=1.e-8,rtol=0.)
            self.assertTrue(np.all(at[::2]>at[1::2]))

    def test_calibration_bounds(self):
        self.assertEqual(128,len(combinations()))
        x=Cell(cases()[22],combinations())
        a,b=measured(x,-1.),measured(x,1.)
        np.testing.assert_array_equal(a[::2],a[1::2])
        self.assertTrue(np.all(a[:,1:]>b[:,:-1]))
        rng=np.random.default_rng(110)
        for _ in range(5):
            y=interpolate(rng.uniform(a,b,(128,len(KNOTS))))
            self.assertTrue(np.all(y>=interpolate(a)))
            self.assertTrue(np.all(y<=interpolate(b)))

    def test_independent_constraints(self):
        m=evaluate(cases()[22])
        self.assertEqual(m["control"]["passed"],74)
        self.assertEqual([x["passed"] for x in m["bounds"]],[128,128,128,0])
        self.assertEqual(m["limiting_N"],1.07)
        self.assertTrue(25<m["smallest_um"]<26)
        # Calibrating a force command cannot add compression margin to a short coil.
        b=evaluate(cases()[21])
        self.assertGreater(b["bad_geometry"],0)
        self.assertEqual(b["ideal"]["passed"]+b["bad_geometry"],128)
