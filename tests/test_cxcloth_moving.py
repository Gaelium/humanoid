"""A moving cylindrical sensor, isolated material slip and transient translation."""
import unittest

import numpy as np

from cxcloth.moving import Probe, Skin, barrel_sites
from robot.textile import rectangle


class Moving(unittest.TestCase):
    def setUp(self):
        self.skin = Skin(.002, 2., 5.e7, .35)
        self.packet = np.zeros((6, 3))
        self.packet[1:4] = np.eye(3)
        self.packet[0] = [.006, 0., .027+.0039]

    def test_caps_and_back_excluded(self):
        x = np.array([[0., 0., 0.], [0., .033, 0.], [0., 0., .005], [.004, 0., 0.]])
        v = np.zeros_like(x)
        area = np.full(len(x), 2.e-6)
        ids, force, speed = barrel_sites(x, v, area, self.packet, 1, self.skin)
        np.testing.assert_array_equal(ids, [0])
        np.testing.assert_allclose(force, [.01])
        np.testing.assert_array_equal(speed, [[0., 0., 0.]])

    def test_face_motion_and_stick(self):
        x = np.array([[0., 0., 0.]])
        p = self.packet
        p[4] = [.03, -.01, .008]
        p[5] = [.2, .1, .3]
        v = p[4]+np.cross(p[5], x-p[0])
        _, f, relative = barrel_sites(x, v, np.array([1.e-5]), p, 1, self.skin)
        np.testing.assert_allclose(f, [.05])
        np.testing.assert_allclose(relative, 0., atol=1.e-14)
        v += [.006, 0., -.001]
        _, smaller, relative = barrel_sites(x, v, np.array([1.e-5]), p, 1, self.skin)
        self.assertLess(smaller[0], f[0])
        np.testing.assert_allclose(relative, [[.006, 0., 0.]], atol=1.e-14)

    def test_away_and_back_is_visible(self):
        grid = rectangle((7, 5), (.024, .016))
        grid.vertices[:, :2] -= [.012, .008]
        sensor = Probe(grid, .024, 0., self.skin)
        p = np.stack([self.packet, self.packet])
        zero = np.zeros(2)
        for index, mm in enumerate([0., 5., 6., 6., 5., 5., 0.]):
            x = grid.vertices+[mm*.001, 0., 0.]
            sensor.observe(20*index, x, x*0., p, zero, zero)
        result = sensor.score()
        self.assertTrue(result["edge"]["inward_20ms"])
        self.assertTrue(result["body"]["inward_20ms"])
        self.assertFalse(result["body"]["outward_20ms"])
        self.assertEqual(sensor.rows[-1]["body_x_mm"], 0.)
        self.assertFalse(result["inboard"]["resolved"])
        with self.assertRaises(ValueError):
            sensor.observe(180, x, x*0., p, zero, zero)

    def test_relative_speed_is_not_material_translation(self):
        grid = rectangle((7, 5), (.024, .016))
        grid.vertices[:, :2] -= [.012, .008]
        sensor = Probe(grid, .024, 0., self.skin)
        p = np.stack([self.packet, self.packet])
        p[0, 4, 0] = -.01
        p[1, 0, 0] = -.1
        x = grid.vertices
        zero = np.zeros(2)
        # Feed analytically identical instantaneous and exchange sums.
        for index in range(8):
            t = .005*index
            p[0, 0, 0] = .006-.01*t
            from cxcloth.moving import point_values
            pos = point_values(x, sensor.ids, sensor.weights)
            _, f, _ = barrel_sites(pos, pos*0., sensor.area, p[0], 1, self.skin)
            sensor.observe(20*index, x, x*0., p, np.array([f.sum(), 0.]), zero)
        result = sensor.score()
        self.assertTrue(result["inboard"]["resolved"])
        self.assertGreater(result["inboard"]["loaded_path_mm"], .33)
        self.assertLessEqual(result["inboard"]["loaded_path_mm"], .351)
        self.assertFalse(result["outboard"]["resolved"])
        self.assertEqual(result["edge"]["inward_mm"], 0.)

    def test_exchange_reads_before_integrating(self):
        from types import SimpleNamespace
        from cxcloth.moving import Watch

        class Buffer:
            def __init__(self):
                self.x = np.zeros((6, 3))

            def numpy(self):
                return self.x

        class Contact:
            arm = SimpleNamespace(packet=np.ones((2, 6, 3)))
            normal = other = np.ones(2)

            def step(self, shell):
                shell.x.x[:] += 1.
                return True

        class Sensor:
            mass = [1., 1., 1.]

            def __init__(self):
                self.rows = []

            def observe(self, tick, x, v, p, n, o):
                self.rows.append((tick, len(x), x[0, 0]))

            def score(self):
                return self.rows

        shell = SimpleNamespace(x=Buffer(), v=Buffer())
        observer = Watch(Contact(), Sensor(), 20, 60)
        for i in range(20):
            self.assertTrue(observer.step(i, shell))
        with self.assertRaises(ValueError):
            observer.finish()
        for i in range(20, 65):
            self.assertTrue(observer.step(i, shell))
        self.assertEqual(observer.finish(), [(20, 3, 20.), (40, 3, 40.)])
        self.assertEqual(shell.x.x[0, 0], 65.)

    def test_aim_and_depth_are_independent(self):
        from cxcloth.moving import target_rows
        names = ["Stand by", "Extend", "Descend", "Touch", "Grip", "Lift", "Release"]
        original = np.zeros((len(names)+1, 14))
        original[:, 0] = np.arange(len(names)+1)
        ref = original.copy()
        changed = target_rows(original, names, np.pi/2., 11.5, .25)
        np.testing.assert_array_equal(original, ref)
        np.testing.assert_array_equal(changed[:, :2], original[:, :2])
        np.testing.assert_array_equal(changed[:, 5:], original[:, 5:])
        np.testing.assert_allclose(changed[2:, 3], .0105)
        np.testing.assert_allclose(changed[:, 2], 0., atol=1.e-12)
        np.testing.assert_allclose(changed[:, 4], [0., 0., 0., -.00025, -.00025, -.00025, 0., 0.])
        np.testing.assert_array_equal(target_rows(original, names, .13, 1., 0.), original)
        with self.assertRaises(ValueError):
            target_rows(original, names, .13, 11.5, .28)
