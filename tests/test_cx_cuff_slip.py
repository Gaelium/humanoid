import unittest

import numpy as np

from cx.cuff_slip import deformation


class CuffMotion(unittest.TestCase):
    def setUp(self):
        self.points = np.array([[1.,2.,0.],[6.,-1.,0.],[3.,0.,0.],[0.,-3.,1.],[2.,0.,4.]])

    def test_translation_over_limit_is_retained(self):
        delta = np.broadcast_to([5.,0.,-12.],self.points.shape)
        result = deformation(self.points,delta)
        self.assertAlmostEqual(result["p90_mm"],13.)
        self.assertAlmostEqual(result["centered_mm"],0.)
        self.assertAlmostEqual(result["shape_mm"],0.)
        np.testing.assert_array_equal(result["translation_mm"],[5.,0.,-12.])

    def test_rigid_rotation_is_still_slip(self):
        turn = np.array([[0.,0.,-1.],[0.,1.,0.],[1.,0.,0.]])
        delta = self.points@turn-self.points
        result = deformation(self.points,delta)
        self.assertAlmostEqual(result["p90_mm"],np.percentile(np.linalg.norm(delta,axis=1),90))
        self.assertAlmostEqual(result["rotation_deg"],90.)
        self.assertGreater(result["centered_mm"],1.)
        self.assertAlmostEqual(result["shape_mm"],0.)

    def test_reflection_is_not_a_rigid_turn(self):
        delta = self.points*[-2.,0.,0.]
        self.assertGreater(deformation(self.points,delta)["shape_mm"],.5)

    def test_no_missing_material_records(self):
        for value in [self.points[:2],self.points*np.nan]:
            with self.assertRaises(RuntimeError):
                deformation(value,value)
