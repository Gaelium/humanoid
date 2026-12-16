"""Synthetic optical checks for the motion guard. No recorded states or GPU."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from robot import depth
from cxsense import motion_frames as source, motionbench as study, optics, selfview as guard


def camera():
    return depth.Camera((0., 0., 0.), (1., 0., 0.), 16, 8, 12.)


def packet(t, distance=0., angle=0.):
    return guard.Packet(t, (0.,)*12, (.04,)*4, (distance, angle))


class PacketTests(unittest.TestCase):
    def test_age_and_kinematic_limits_are_checked_before_projection(self):
        cam = camera()
        f = optics.Frame(cam, np.full((8, 16), 1000, np.uint16))
        stale = guard.Input(f, f, packet(0), packet(50), 101)
        self.assertEqual(guard.prepare(stale, "M", None)[1], "timing_or_calibration")
        with patch.object(guard.home_view, "calibration", return_value=cam):
            self.assertFalse(stale.valid())
            legal = guard.Input(f, f, packet(0), packet(50, .04), 100)
            self.assertTrue(legal.valid())
            self.assertEqual(guard.prepare(legal, "D", None)[0], (f, f))
            jump = guard.Input(f, f, packet(0), packet(50, .041), 100)
            self.assertEqual(guard.prepare(jump, "M", None), (None, "odometry"))
        self.assertIsNone(guard.relative(packet(0), packet(50, angle=.06)))
        with self.assertRaises(ValueError):
            guard.Packet(0, (0.,)*11, (.04,)*4, (0., 0.))
        with self.assertRaises(ValueError):
            packet(0, np.nan)

    def test_mask_union_applies_to_both_frames(self):
        cam = camera()
        f = optics.Frame(cam, np.full((8, 16), 1000, np.uint16))
        obs = guard.Input(f, f, packet(0), packet(50), 100)
        project = SimpleNamespace(mask=lambda p: np.indices((8, 16))[1] == p.measured_ms//50)
        with patch.object(guard.home_view, "calibration", return_value=cam):
            for method in ("M", "P"):
                frames, reason = guard.prepare(obs, method, project)
                self.assertFalse(reason)
                for image in frames:
                    self.assertEqual(np.count_nonzero(image.image), 112)
                    self.assertFalse(image.image[:, :2].any())
                    self.assertFalse(image.image.flags.writeable)
        self.assertTrue((f.image == 1000).all())

    def test_odometry_projection_identity_missing_and_forward(self):
        cam = camera()
        data = np.full((8, 16), 1000, np.uint16)
        data[1:4, 6] = 0
        eye = guard.relative(packet(0), packet(50))
        np.testing.assert_array_equal(guard.register(cam, data, eye), data)
        move = guard.relative(packet(0), packet(50, .01))
        np.testing.assert_array_equal(guard.register(cam, data, move), np.where(data > 0, 990, 0))


class FixtureTests(unittest.TestCase):
    def test_no_noise_reassignment_when_a_ray_is_lost(self):
        s = SimpleNamespace(cos=np.ones(128), cam=camera(), noise=.02, drop=0.)
        d = np.ones(128)
        a = source.frame(s, d, 1, 8)
        d[0] = -1.
        b = source.frame(s, d, 1, 8)
        np.testing.assert_array_equal(a.image.ravel()[1:], b.image.ravel()[1:])
        self.assertEqual(b.image[0, 0], 0)
        self.assertNotEqual(b.digest, source.frame(s, d, 1, 9).digest)

    def test_selection_uses_consecutive_frames(self):
        phases = np.array(["start"]+["Approach"]*30+["idle"]+["Reach"]*17)
        plan = list(source.indices(phases).values())
        self.assertEqual(len(plan), 32)
        self.assertEqual([i for _, i, check in plan if check], [2, 30, 33, 48])
        phases[5] = "gap"
        with self.assertRaises(ValueError):
            source.indices(phases)

    def test_visible_patch_requires_real_nearer_returns(self):
        cam = camera()
        ordinary = np.full((8, 16), 1000, np.uint16)
        a = optics.Frame(cam, ordinary)
        for count, expected in ((16, True), (14, False)):
            label = np.zeros_like(ordinary)
            label[:4, :4] = 1
            label[3, 4-(16-count):4] = 0
            b = optics.Frame(cam, (ordinary-6*label).astype(np.uint16))
            survey = source.score(label, a, b, 1)
            self.assertEqual(survey["visible"], expected)
            self.assertEqual(survey["largest_patch"], count)
        lost = optics.Frame(cam, np.zeros_like(ordinary))
        self.assertFalse(source.score(label, a, lost, 1)["visible"])


class AccountingTests(unittest.TestCase):
    def test_no_credit_for_an_ordinary_stop_or_intersection(self):
        row = dict(survey=dict(penetration_mm=0., visible=True),
                   decisions={k: {m: {"result": "unknown" if k == "outage" else
                                      "changed" if k == "can" or (k == "moving" and m == "D") else "pass"}
                                  for m in guard.METHODS} for k in source.CONDITIONS})
        self.assertFalse(study.credit(row, "D"))
        self.assertTrue(study.credit(row, "M"))
        rec = study.counts([row]*16, "M")
        self.assertEqual((rec["gains"], rec["losses"], rec["late_unflagged"]), (16, 0, 16))
        self.assertTrue(rec["pass_gate"])
        row["survey"]["penetration_mm"] = .01
        self.assertFalse(study.credit(row, "M"))
        self.assertFalse(study.counts([row]*16, "M")["pass_gate"])
        row["survey"].update(penetration_mm=0., visible=False)
        self.assertFalse(study.credit(row, "M"))

    def test_event_recorder_guard(self):
        with patch.dict(study.os.environ, {"CX_GPU_GUARDED": "0"}):
            with self.assertRaisesRegex(RuntimeError, "cx.device"):
                study.Events()


if __name__ == "__main__":
    unittest.main()
