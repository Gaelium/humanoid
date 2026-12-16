"""Known sections and clocks for a read-only cuff geometry observer."""
import math
import unittest

import numpy as np

from cxcloth.gather import GRIP, LIFT, MOVIE, aperture, measure, summarize

FACES = np.array([[0, 1, 2], [0, 2, 3]])


def chart(a, b):
    return np.array([[-a, -b], [a, -b], [a, b], [-a, b]], dtype=float)


def tips(radius, gap):
    rotation = np.array([[0., 1., 0.], [0., 0., 1.], [1., 0., 0.]])
    dx = .001*(radius+gap/2.)
    return np.array([np.r_[x, 0., 0., rotation.ravel()] for x in (dx, -dx)])


class Gather(unittest.TestCase):
    def test_intersection_with_no_original_vertex_inside(self):
        uv = chart(10., 40.)
        u, v = uv.T
        q = np.column_stack((u, v, u, 2.+v*.01, uv))
        for f in (FACES, FACES[:, ::-1], np.array([[1, 2, 3], [3, 0, 1]])):
            result = measure(q, f, 4.)
            for key, expected in dict(prism_mm2=256., center_mm2=128., raised_mm2=64.,
                                      z_mm=2., rise_mm=2.32).items():
                self.assertAlmostEqual(result[key], expected)

    def test_vertical_material_counts_even_with_zero_horizontal_area(self):
        uv = chart(2., 6.)
        u, v = uv.T
        q = np.column_stack((0.*u, v, u, 3.+0.*u, uv))
        result = measure(q, FACES, 4.)
        self.assertAlmostEqual(result["prism_mm2"], 48.)
        self.assertAlmostEqual(result["raised_mm2"], 24.)
        self.assertEqual(result["z_mm"], 2.)

    def test_a_descending_hand_alone_is_insufficient(self):
        uv = chart(2., 6.)
        q = np.column_stack((uv, np.ones(4), np.zeros(4), uv))
        flat = measure(q, FACES, 4.)
        self.assertEqual(flat["center_mm2"], 48.)
        self.assertEqual(flat["raised_mm2"], 0.)
        q[:, 3] = 2.
        self.assertEqual(measure(q, FACES, 4.)["raised_mm2"], 48.)
        for gap in (0., -.1):
            closed = measure(q, FACES, gap)
            self.assertIsNone(closed["z_mm"])
            self.assertIsNone(closed["rise_mm"])
            self.assertEqual(closed["prism_mm2"], 0.)

    def test_aperture_and_co_motion(self):
        co, si = math.cos(.87), math.sin(.87)
        turn = np.array([[co, -si, 0.], [si, co, 0.], [0., 0., 1.]])
        origin = np.array([.777, -.03, .826])
        for radius in (2., 8.):
            pose = tips(radius, 4.)
            pose[:, :3] = pose[:, :3]@turn.T+origin
            pose[:, 3:] = (turn@pose[:, 3:].reshape(2, 3, 3)).reshape(2, 9)
            center, basis, gap = aperture(pose, radius)
            self.assertAlmostEqual(gap, 4.)
            np.testing.assert_allclose(center, origin, atol=1.e-14)
            np.testing.assert_allclose(basis, turn, atol=1.e-14)
            _, swapped, _ = aperture(pose[::-1], radius)
            np.testing.assert_allclose(swapped, turn*[[-1., -1., 1.]], atol=1.e-14)

    def test_skew_rejected(self):
        pose = tips(2., 4.)
        pose[0, 1] = .0002
        with self.assertRaises(ValueError):
            aperture(pose, 2.)

    def test_requires_adjacent_grip_frames(self):
        rows = [dict(tick=t, gap_mm=4., inboard_N=.05, outboard_N=.05, lower_N=0.,
                     prism_mm2=32., center_mm2=16., raised_mm2=0., z_mm=.1, rise_mm=2.)
                for t in range(GRIP, LIFT+1, MOVIE)]
        for i in (0, 1, 2, -2, -1):
            rows[i]["raised_mm2"] = 16.
        rows[0]["outboard_N"] = .001
        rows[1]["gap_mm"] = 3.99
        result = summarize(rows)
        self.assertEqual(result["grip_frames"], 40)
        self.assertEqual(result["bilateral_50mN"], 39)
        self.assertEqual(result["first_outboard_mN"], dict(tick=GRIP+MOVIE, gap_mm=3.99))
        self.assertEqual(result["combined_ticks"], [GRIP+2*MOVIE, LIFT-MOVIE])
        self.assertFalse(result["inspect"])
        rows[1]["gap_mm"] = 4.
        self.assertTrue(summarize(rows)["inspect"])
        with self.assertRaises(ValueError):
            summarize(rows[1:])
