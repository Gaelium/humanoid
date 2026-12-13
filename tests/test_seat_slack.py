import unittest
import numpy as np

from scripts.seat_trials import cases,preferred
from robot import seat_slack as seat,early_fit


class Seats(unittest.TestCase):
    def test_zero_reference(self):
        c=next(cases())
        x=seat.Seated(c,seat.CORNERS[:128])
        y=early_fit.Physical(c,seat.CORNERS[:128,4:])
        for mm in (0.,.015,.21,1.18,2.,2.75):
            np.testing.assert_array_equal(x.reaction(mm),y.reaction(mm))
        self.assertEqual(len(list(cases())),24)

    def test_preload_limits_bracket(self):
        c=dict(next(cases()),fit="pressed")
        x=seat.Seated(c,-np.ones((1,11)))
        q=x.start[0,1]
        p0=x.reaction(q,left=True)[0]
        p1=x.reaction(q)[0]
        self.assertGreater(p1,p0)
        self.assertAlmostEqual(x.stroke(q)[0,1],.020)
        self.assertAlmostEqual(x.stroke(q,left=True)[0,1],0.)
        self.assertAlmostEqual(x.inverse(.5*(p0+p1))[0],q,places=10)
        self.assertAlmostEqual(x.reaction(q-1.e-10)[0],p0)
        delta=np.sin(q/seat.PITCH)*x.mu[0]+np.cos(q/seat.PITCH)
        self.assertAlmostEqual(p1-p0,.020*x.k[0,1]*x.r[0,1]*delta/(2.*seat.PITCH))

    def test_clearance_and_free_length(self):
        c=dict(next(cases()),fit="bare",free_um=100)
        signs=seat.CORNERS.copy()
        x=seat.Seated(c,signs)
        self.assertAlmostEqual(x.seat.max(),.145)
        self.assertAlmostEqual(x.seat.min(),-.145)
        # Opposite free length errors leave identical dead-solid distance
        # if the physical pocket itself does not change.
        signs[:,2:4]*=-1.
        y=seat.Seated(c,signs)
        np.testing.assert_allclose(x.available-x.stroke(2.75),y.available-y.stroke(2.75),atol=2.e-12)
        z=seat.Seated(dict(c,fit="clear45"),signs)
        self.assertTrue(np.all(z.seat>=0.))
        self.assertGreater(np.max(z.start_force-z.start),.03)
        self.assertTrue(np.allclose(z.stroke(z.start_force[:,1])[:,1],0.))

    def test_selection_does_not_count_jumps(self):
        rows=[dict(initial=c,metrics=dict(four=2048,corners=2048)) for c in cases()]
        self.assertEqual(preferred(rows),"clear45")
        rows[-1]["metrics"]["four"]=2047
        self.assertEqual(preferred(rows),"clear20")
        for r in rows:
            if seat.FITS[r["initial"]["fit"]][0]>=0.:
                r["metrics"]["four"]=2047
        self.assertIsNone(preferred(rows))

    def test_invalid(self):
        c=next(cases())
        with self.assertRaises(ValueError):
            seat.Seated(c,np.zeros((4,10)))
        with self.assertRaises(ValueError):
            seat.Seated(dict(c,free_um=200),seat.CORNERS)
