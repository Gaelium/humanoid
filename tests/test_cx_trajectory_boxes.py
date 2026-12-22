import unittest

import numpy as np

from cx import trajectory_boxes as boxes


class ClearanceChecks(unittest.TestCase):
    def test_boundaries_cannot_hide_in_small_average(self):
        source = np.array([0.,.0002,.0008,.002,.008,.012])
        self.assertTrue(boxes.compare(source,source)["passed"])
        result = boxes.compare(source,source-1.e-12)
        self.assertFalse(result["passed"])
        self.assertEqual(sum(result["changed"].values()),6)
        self.assertFalse(boxes.compare(source,source+1.1e-9)["passed"])
        with self.assertRaises(RuntimeError):
            boxes.compare(source,source*np.nan)

    def test_shapes_and_axes(self):
        data = boxes.stress()
        self.assertEqual(data["pose"].shape,(108,2,4,3))
        self.assertTrue(np.allclose(np.linalg.det(data["pose"][:,:,1:]),1.))
