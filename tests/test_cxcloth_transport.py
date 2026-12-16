"""Synthetic bounds, source validation and paired material motion checks."""
from types import SimpleNamespace
import unittest

import numpy as np

from cxcloth import reaction
from cxcloth.transport import barrel, classify, force_window, frame, patch_motion, planar_bounds, separation


class Geometry(unittest.TestCase):
    def test_axis_and_low_line(self):
        axis = np.array([0., .8, -.6])
        center = np.array([1., 0., 50.])
        mi, low = barrel(center, axis, 8.)
        self.assertAlmostEqual(mi, 43.6)
        self.assertAlmostEqual(low, 24.4)
        mi2, low2 = barrel(center, -axis, 8.)
        self.assertAlmostEqual(mi, mi2)
        self.assertAlmostEqual(low, low2)
        with self.assertRaises(ValueError):
            barrel(center, axis*1.1, 2.)
        yaw = .7
        world = np.array([np.cos(yaw), np.sin(yaw), 0.])
        np.testing.assert_allclose(world@frame(yaw), [1., 0., 0.], atol=1.e-14)

    def test_bounds_close_on_level_cylinder(self):
        centers = np.array([[1., 0., 10.75], [-1., 1., 10.75], [-5., 1., 10.75]])
        axes = np.tile([0., 1., 0.], (3, 1))
        witness, upper = planar_bounds(centers, axes, 2., 63.68, 25.)
        exact = 4.-np.hypot([0., 1., 5.], 3.75)
        np.testing.assert_allclose(witness, exact, atol=1.e-8)
        np.testing.assert_allclose(upper, exact, atol=1.e-8)
        self.assertTrue(np.all(upper >= witness-1.e-12))

    def test_endcap_is_not_a_capsule(self):
        a = np.array([0., 1., 0.])
        c = np.array([3., 66., 10.25])
        self.assertAlmostEqual(separation(np.array([3., 34., 7.]), c, a, 2.), 1.25)
        d = np.hypot(1.25, 2.)
        self.assertAlmostEqual(separation(np.array([3., 32., 7.]), c, a, 2.), d)
        witness, upper = planar_bounds(c, a, 2., 64., 20.)
        self.assertAlmostEqual(witness, 2.-d)
        self.assertLess(witness, 0.)
        self.assertGreater(upper, 0.)

    def test_oblique_bracket(self):
        from scipy.optimize import minimize
        for yaw in (.23, -.05):
            a = np.array([yaw, 1., -.001])
            a /= np.linalg.norm(a)
            for x in (-.6, 8., 28.):
                c = np.array([x, 1., 10.9])
                lo, hi = planar_bounds(c, a, 2., 63.68, 27.)

                def objective(p):
                    return separation(np.r_[p, 7.], c, a, 2.)
                res = minimize(objective, (3., 0.), method="L-BFGS-B", bounds=[(0., 27.), (-31.84, 31.84)],
                               options=dict(ftol=1.e-14, gtol=1.e-10))
                self.assertLessEqual(lo-1.e-6, 2.-res.fun)
                self.assertLessEqual(2.-res.fun, hi+1.e-6)


class Movement(unittest.TestCase):
    def setUp(self):
        self.a = np.array([[0., -1., 7.], [4., 1., 7.], [9., 0., 7.]])
        self.wide = np.array([[21., 0., 12.], [-19., 0., 12.]])
        self.closed = np.array([[3., 0., 12.], [-1., 0., 12.]])
        self.top = np.array([[.0001, 0.], [.002, 0.], [.003, 0.]])
        self.times = np.arange(3)*.00025

    def window(self, top):
        return force_window(self.times, top, self.top*0., .00025)

    def test_sweep_and_no_touch_are_distinct(self):
        motion = patch_motion(self.a, self.a.copy(), self.wide, self.closed)
        no_touch = self.window(self.top*0.)
        weak = self.window(self.top)
        self.assertEqual(weak["inboard"]["over_mN_ticks"], 2)
        self.assertEqual(weak["inboard"]["positive_ticks"], 3)
        self.assertEqual(weak["outboard"]["positive_ticks"], 0)
        self.assertEqual(motion["inboard"]["crossed"], 2)
        self.assertIn("inboard_no_resolved_touch", classify(motion, no_touch, no_touch))
        self.assertIn("inboard_sweep_past_stationary_patch", classify(motion, weak, no_touch))
        pair = self.window(self.top*0.+.05)
        self.assertEqual(classify(motion, pair, pair), ["bilateral_pre_lift_load"])

    def test_translations_and_uplift(self):
        weak = self.window(self.top)
        for dx, key in ((4., "patch_displaced_inward"), (-4., "patch_displaced_outward")):
            motion = patch_motion(self.a, self.a+[dx, 0., 0.], self.wide, self.closed)
            tags = classify(motion, weak, weak)
            self.assertIn(key, tags)
            self.assertNotIn("inboard_sweep_past_stationary_patch", tags)
        b = self.a.copy()
        b[2, 2] += 4.
        motion = patch_motion(self.a, b, self.wide, self.closed)
        self.assertIn("local_rise", classify(motion, weak, weak))

    def test_bad_frames(self):
        with self.assertRaises(ValueError):
            patch_motion(self.a, self.a[:1], self.wide, self.closed)
        with self.assertRaises(ValueError):
            force_window(self.times*2., self.top, self.top, .00025)
        with self.assertRaises(ValueError):
            self.window(-self.top)

    def test_synthetic_summary(self):
        ticks = np.arange(500, 6551)
        n = len(ticks)
        dt = .00025
        stack = SimpleNamespace(layers=[dict(size=[.2, .08], yaw=0.)], strata=[(3, .002, 2.)])
        plan = SimpleNamespace(names=["Touch", "Grip", "Lift"], path=SimpleNamespace(t=[.85, .9, 1.6]))
        row = dict(initial=dict(dt=dt, short_end="ab"),
                   metrics=dict(bite=0., lower_peak_N=0., lower_lift_mm=.4, lower_drag_mm=.2), events=["collision"])
        origin = np.array([.1, 0., 0.])
        tcp = np.tile([.001, 0., .038], (n, 1))
        a = self.a*.001
        meta = {"task": {"patches": {"0": (np.arange(3), a-tcp[0])}}}
        forces = np.zeros((n, 2, 3, 3))
        forces[(ticks >= 4200) & (ticks < 5680), 0, 2, 0] = .007
        arrays = dict(w_before=a, journal=forces)
        f = np.clip((ticks-3600.)/2100., 0., 1.)
        centers = (self.wide+(self.closed-self.wide)*f[:, None, None])*.001
        packet = np.zeros((n, 2, 6, 3))
        packet[:, :, 3, 2] = 1.
        data = dict(ticks=ticks, origin=origin, tcp=tcp, centers=centers,
                    axes=np.tile([0., 1., 0.], (n, 2, 1)), packet=packet)
        result = reaction.summarize(row, meta, arrays, data, {"first_pad_s": 5700*dt}, plan, stack)
        self.assertEqual(result["final_120_ms"]["samples"], 480)
        self.assertEqual(result["touch_to_first_pad"]["inboard"]["over_mN_ticks"], 1480)
        self.assertIn("inboard_sweep_past_stationary_patch", result["signatures"])
        self.assertIn("outboard_no_resolved_touch", result["signatures"])
        self.assertLess(result["material"]["max_mm"], 1.e-10)
        row["metrics"]["bite"] = 1.
        with self.assertRaises(ValueError):
            reaction.summarize(row, meta, arrays, data, {"first_pad_s": 5700*dt}, plan, stack)
