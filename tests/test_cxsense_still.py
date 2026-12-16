"""Veto fixtures with front planes and calibrated same-pixel correspondences."""
import unittest

import numpy as np

from cxsense import optics, pairs, still, still_study
from robot.depth import Camera


class Temporal(unittest.TestCase):
    def test_announcement_and_gates(self):
        rows = {p: dict(motion=dict(after=0 if p in still_study.STATIC else 72, gains=0),
                        T=dict(accepted=0,scene=dict(losses=0)), TV=dict(accepted=0,scene=dict(losses=0)))
                for p in (*pairs.VARIANTS,*still_study.NEW)}
        self.assertTrue(still_study.decide(rows)["advance"])
        rows["reverse"]["motion"]["after"] = 71
        rows["back_left"]["T"]["accepted"] = 1
        rows["dusk"]["TV"]["scene"]["losses"] = 1
        rows["still_zero"]["motion"]["gains"] = 3
        self.assertEqual(still_study.decide(rows),dict(advance=False,low_detection=["reverse"],
                         travel_acceptances=["back_left"],false_alarms=["still_zero"],static_losses=["dusk"]))

    @staticmethod
    def fixture(x, missing=False):
        cam = Camera((0.,0.,1.3), (1.,0.,1.3), 320, 256, 210.)
        mm = np.full((cam.height,cam.width), x, np.uint16)
        if missing:
            mm[:] = 0
        return optics.Frame(cam, mm)

    def test_plane_and_occlusion(self):
        for sign in (1, -1):
            now = self.fixture(1100)
            old = self.fixture(1100+sign*7)
            shifts = still.planes(now, old)
            self.assertGreater(np.isfinite(shifts).sum(), 12)
            self.assertTrue(np.allclose(shifts[np.isfinite(shifts)], .007*sign))
            self.assertEqual(still.adjacent(shifts), sign)
            result = still.check(now, old)
            self.assertEqual((result.decision,result.reference), ("background_motion",)*2)
        hidden = self.fixture(1100, True)
        self.assertEqual(still.check(now, hidden).decision, "no_static_reference")
        self.assertFalse(np.isfinite(still.planes(now, hidden)).any())
        self.assertEqual(still.check(now, now).decision, "clear")

    def test_local_pair_among_mostly_static_background(self):
        now = self.fixture(1100)
        image = now.image.copy()
        # Entire lower band, outside the upper window used by the incumbent.
        image[180:224] += 7
        answer = still.check(now, optics.Frame(now.camera, image))
        self.assertEqual((answer.reference, answer.decision, answer.sign), ("clear","background_motion",1))

    def test_disjoint_and_opposed_bins(self):
        q = np.full((5,7), np.nan)
        q[0,:3] = [.005, -.005, .005]
        q[1,1] = -.004
        self.assertEqual(still.adjacent(q), 0)
        q[1,1] = -.00401
        self.assertEqual(still.adjacent(q), -1)
        q[1,1] = np.inf
        with self.assertRaises(ValueError):
            still.adjacent(q)

    def test_calibration_check(self):
        left = self.fixture(1100)
        incompatible = Camera((0.,.02,1.3), (1.,0.,1.3), 320, 256, 210.)
        right = optics.Frame(incompatible, left.image)
        with self.assertRaises(ValueError):
            still.check(left, right)
