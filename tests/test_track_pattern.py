"""Passive paired reader and independent error challenges."""
import unittest
import numpy as np
from scripts import track_pattern as model, print_cards


class ReaderTarget(unittest.TestCase):
    def test_screen_density(self):
        values=model.order().ravel()
        np.testing.assert_allclose(np.sort(values),(np.arange(256)+.5)/256)
        with self.assertRaises(ValueError):
            model.order(5)
        with self.assertRaises(ValueError):
            model.pixels("screen",300)

    def test_track_has_dark_exterior(self):
        out=print_cards.gray(600)
        self.assertEqual(out.shape,(1200,1200))
        self.assertTrue((out[550:650,550:650]==26).all())
        self.assertTrue((out[:60,:]==26).all())
        self.assertIn(int(out[600,1100]),[0,255])

    def test_validation_offset_and_fault(self):
        width,field=next(model.fields("screen",600))
        self.assertEqual(width,.5)
        step=2*np.pi/model.SAMPLES
        cal_angles=step*np.arange(model.SAMPLES)
        test=cal_angles+.5*step
        coeff=model.fit(field,cal_angles,True)
        m,err=model.score(field,test,True,"nominal",coeff)
        self.assertLess(m["peak_um"],10.)
        self.assertGreater(m["signal_left"],.98)
        self.assertAlmostEqual(m["rms_um"],np.linalg.norm(err)/np.sqrt(len(test)))
        bad,_=model.score(field,test,True,"blocked",coeff)
        self.assertLess(bad["min_ac"],.5)
        self.assertGreater(bad["readable"],model.SAMPLES//2)
        self.assertGreater(bad["peak_um"],model.MARGIN)
        a,_=model.samples(field,test,False,"nominal")
        b,_=model.samples(field,test,False,"blocked")
        np.testing.assert_array_equal(a,b)

    def test_parity_of_residual(self):
        self.assertEqual(len(np.unique(model.SIGNS,axis=0)),64)
        self.assertAlmostEqual(model.FAST,6.24,6)
        self.assertGreater(model.MARGIN,440.)
        self.assertLess(model.MARGIN,442.)
        with self.assertRaises(ValueError):
            model.samples(np.eye(2),np.zeros(1),True,"unlabeled")
