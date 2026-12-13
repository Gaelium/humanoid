import unittest
from scripts.stem_report import geometry


class GapRecord(unittest.TestCase):
    def test_closest_points(self):
        d=dict(axis=[0.,0.,1.],cylinder_mm=[0.,0.,2.4],box_mm=[0.,0.,2.],
               center_mm=[0.,0.,3.4],radius_mm=10.,height_mm=2.,half_mm=[1.,1.,2.],
               lower_mm=.396,upper_mm=.40,uncertainty_um=4.)
        self.assertAlmostEqual(geometry(d),.4)
        with self.assertRaises(AssertionError):
            geometry(dict(d,half_mm=[1.,1.,1.9]))
        with self.assertRaises(AssertionError):
            geometry(dict(d,center_mm=[0.,0.,3.6]))
        with self.assertRaises(AssertionError):
            geometry(dict(d,uncertainty_um=.5))
