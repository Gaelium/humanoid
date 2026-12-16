"""Small synthetic film and telemetry checks without any graphics driver."""
from types import SimpleNamespace
import unittest

import numpy as np

from cxcloth.coupled_frames import frames, ticks
from cxcloth.coupled_setup import ACTIVATE, MOVIE, LIFT, STEPS
from cxcloth.coupled_view import camera_mix, check_images, style, views


class Stream(unittest.TestCase):
    def test_fixed_interval(self):
        first = ticks(ACTIVATE, 37601)
        second = ticks(37601, 37801)
        np.testing.assert_array_equal(np.r_[first, second], np.arange(0, 37801, MOVIE))
        self.assertEqual(len(ticks(ACTIVATE, LIFT+1)), 296)
        self.assertEqual(len(ticks(ACTIVATE, STEPS)), 449)

    def test_registered_matching_force(self):
        start, end = 37601, 37801
        poses = np.zeros((1, 2, 12))
        poses[:, :, 3:] = np.eye(3).ravel()
        record = dict(views=poses, articles=np.ones((1, 4, 3)),
                      statistics=np.array([[1., .1, .02, 15., .03, .01]]),
                      journal=np.zeros((200, 2, 3, 3)))
        record["journal"][37760-start, :, 2, :2] = [[.02, .03], [.05, 0.]]
        base = np.zeros((4, 3))
        frame, = list(frames(start, end, record, base, 2))
        self.assertEqual(frame[0], 37760)
        np.testing.assert_array_equal(frame[2], record["articles"][0])
        poses[0, 0, 3] = -1.
        with self.assertRaises(ValueError):
            list(frames(start, end, record, base, 2))
        poses[0, 0, 3] = 1.
        record["statistics"][0, 2] *= 2.
        with self.assertRaises(ValueError):
            list(frames(start, end, record, base, 2))

    def test_camera_and_signals(self):
        self.assertEqual(camera_mix(5.), 0.)
        self.assertEqual(camera_mix(10.), 1.)
        self.assertEqual(camera_mix(18.), 0.)
        a = SimpleNamespace(p=SimpleNamespace(phase=lambda t: "Grip"), origin=np.zeros(3),
                            stack=SimpleNamespace(layers=[dict(size=(.2, .06), yaw=.12)]))
        action = views(lambda *args: args, a, 10.)
        self.assertAlmostEqual(action[0][-1], .165)
        self.assertAlmostEqual(action[1][-1], 1.72)
        _, vals, label = style(a, 46000, np.ones(6), np.array([[.05, 0.], [.01, 0.]]), 45778)
        self.assertEqual(vals["inboard_mN"], 50.)
        self.assertEqual(vals["outboard_mN"], 10.)
        self.assertIn("pads met", label)
        with self.assertRaises(ValueError):
            check_images([np.zeros((544, 864, 3), dtype=np.uint8), np.ones((224, 368, 3), dtype=np.uint8)])
