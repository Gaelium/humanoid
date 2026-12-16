"""Host-only tests of the directional warning and synthetic CUDA oracle fixtures."""
import os
import unittest
from unittest.mock import patch

import numpy as np

from cxsense import foreground as f, front_smoke
from cxsense.selfview import Packet
from robot.depth import Camera


def fixture():
    return Camera((0., 0., .9), (1., 0., .9), 64, 48, 50.)


class ForegroundTests(unittest.TestCase):
    def test_disjoint_depth_fixtures(self):
        cam = fixture()
        expected = {"intrusion", "behind", "moving"}
        for name, q in front_smoke.synthetic(cam):
            observed = f.reference(cam, q)
            self.assertEqual(f.classify(*observed)["result"] == "changed", name in expected)
            if name in expected:
                self.assertEqual(observed, (225, 25))

    def test_forecast_is_delayed_and_bounded(self):
        first = Packet(0, (0.,)*12, (.045,)*4, (0., 0.))
        last = Packet(50, (.1,)*12, (.042,)*4, (0., 0.))
        future, limited = f.forecast(first, last)
        self.assertTrue(limited)
        self.assertEqual(future.measured_ms, 100)
        self.assertAlmostEqual(future.joint[0], .120)
        self.assertAlmostEqual(future.joint[1], .200)
        self.assertAlmostEqual(future.gap[0], .040)
        with self.assertRaises(ValueError):
            f.forecast(first, first)

    def test_only_matching_robot_surface_suppresses_warning(self):
        a, b = [np.zeros((40, 52), np.uint16) for _ in range(2)]
        a[5, 5], b[30, 32] = 620, 710
        y, x = np.array([7, 7, 11, 24, 23]), np.array([1, 0, 11, 38, 30])
        depth = np.array([600, 850, 639, 715, 712])
        seen = f.expected_self((a, b), y, x, depth)
        self.assertEqual(seen.tolist(), [True, False, True, True, False])

    def test_unknown_and_malformed_values_fail_closed(self):
        answer, query = f.check(None, dict(result="unknown", reason="coverage"), None, None)
        self.assertEqual(answer, dict(result="unknown", reason="coverage"))
        self.assertIsNone(query)
        with self.assertRaises(ValueError):
            f.check(None, dict(result="maybe"), None, None)
        with self.assertRaises(ValueError):
            f.classify(4, 5)
        with patch.dict(os.environ, {"CX_GPU_GUARDED": "0"}):
            with self.assertRaisesRegex(RuntimeError, "cx.device"):
                front_smoke.guarded(fixture())


if __name__ == "__main__":
    unittest.main()
