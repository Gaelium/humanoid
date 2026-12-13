import unittest
import numpy as np

from scripts.shaft_report import envelope


class PositionEnvelope(unittest.TestCase):
    def test_motion_between_samples(self):
        # Opposite triangular pulses vanish at all stored samples.
        t=np.arange(1601)/8000.
        pos=12.+20.*np.minimum(t%.01,.01-t%.01)
        neg=24.-pos
        frame=lambda trace:dict(slide_peak=20.,position_mm=trace[::80],final_mm=trace[-1])
        observed,limit=envelope(frame(pos),frame(neg))
        self.assertLess(observed,1.e-9)
        self.assertGreaterEqual(limit,np.max(abs(pos-neg)))
        self.assertLess(limit,.21)

    def test_final_position(self):
        x=dict(position_mm=[1.,2.,3.],final_mm=2.,slide_peak=26.)
        value,limit=envelope(x,dict(x,final_mm=2.25))
        self.assertEqual(value,0.)
        self.assertGreater(limit,.5)
