"""Sample identity and engineering limits on synthetic calibration data."""
import unittest

import numpy as np

from cx.rigid import N, PHASES, compare, indices


class Rigid(unittest.TestCase):
    def test_draw(self):
        phases = np.repeat(PHASES, 17)
        idx = indices(phases)
        self.assertEqual(len(idx), N)
        for i in range(len(PHASES)):
            self.assertEqual(idx[8*i], 17*i)
            self.assertEqual(idx[8*i+7], 17*i+16)
        with self.assertRaises(ValueError):
            indices(np.repeat(PHASES, 7))
        phases[5] = "Grip"
        with self.assertRaises(ValueError):
            indices(phases)

    def test_quaternion_and_errors(self):
        a = np.zeros((N, 25))
        a[:,3] = 1.
        b = a.copy()
        b[:,3] *= -1
        self.assertTrue(compare(a,b)["all_within"])
        for i, k in enumerate((0, 9, 20, 23)):
            b[i,k] += .3
        result = compare(a,b)
        self.assertEqual(result["failures"], list(range(4)))
        self.assertEqual(result["per_phase"]["Approach"], 4)
        with self.assertRaises(ValueError):
            compare(a, b[1:])
        b[5,0] = np.nan
        with self.assertRaises(ValueError):
            compare(a,b)
