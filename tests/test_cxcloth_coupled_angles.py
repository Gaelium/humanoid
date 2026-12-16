"""Nominal G3 inspection projections, independent of graphics context."""
import math
from types import SimpleNamespace
import unittest

import numpy as np

from cxcloth.coupled_angles import VARIANTS, interval, view_pair


class Angles(unittest.TestCase):
    def test_foreground_and_gap_tradeoff(self):
        yaw = .13
        a = SimpleNamespace(stack=SimpleNamespace(layers=[dict(yaw=yaw, size=(.20276, .08379))]),
                            origin=np.array([.858, -.014, .783]))
        def camera(focus, angle, altitude, span):
            az = math.radians(angle)
            return focus, np.array([math.cos(az), math.sin(az), 0.]), span
        wall = np.r_[1.140, -.89, 1., np.eye(3).ravel()]
        u = np.array([math.cos(yaw), math.sin(yaw), 0.])
        axis = np.array([-math.sin(yaw), math.cos(yaw), 0.])
        rotation = np.column_stack((u, [0., 0., -1.], axis))
        poses = np.array([np.r_[d*u, rotation.ravel()] for d in (.02, -.02)])
        data = []
        for name in VARIANTS:
            main, _ = view_pair(camera, a, 9.44, name)
            data.append(interval(main, wall, np.array([.175, .019, 1.]), poses, .002))
        original, oblique, tight = data
        self.assertLess(original["partition_edge_px"], 864.)
        self.assertGreater(oblique["partition_edge_px"], 864.)
        self.assertGreater(tight["partition_edge_px"], 864.)
        self.assertAlmostEqual(original["projected_4mm_gap_mm"], 4.)
        self.assertLess(oblique["projected_4mm_gap_mm"], 0.)
        self.assertAlmostEqual(tight["projected_4mm_gap_mm"], 4.)
