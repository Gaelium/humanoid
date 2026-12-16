"""Synthetic fixtures for the selective fusion and motion sensitivity screen."""
import unittest
from unittest.mock import patch

import numpy as np

from cxsense import fusion, optics, pairs, reverse
from robot import depth, depth_pose, home_layout, home_view


class FusionTests(unittest.TestCase):
    def test_census_and_pilot_gates(self):
        inventory = pairs.jobs()
        self.assertEqual(len(inventory),710)
        self.assertEqual(sum(len(pairs.methods(k)) for _,k in inventory.values()),3740)
        fixtures = {p:dict(n=35 if p=="glass" else 75,methods={
            tag:dict(scene=0,wrong_scene=0,wrong_target=0,
                     motion_pause=2 if p=="nominal" else 72)
            for tag in ("T","TV")}) for p in pairs.VARIANTS}
        fixtures["dusk"]["methods"]["TV"]["scene"] = 5
        self.assertTrue(pairs.decisions(fixtures)["consider_static_action"])
        self.assertTrue(pairs.decisions(fixtures)["stationarity"])
        fixtures["glass"]["methods"]["TV"]["wrong_scene"] = 1
        fixtures["back_left"]["methods"]["T"]["motion_pause"] = 71
        outcome = pairs.decisions(fixtures)
        self.assertFalse(outcome["consider_static_action"])
        self.assertFalse(outcome["stationarity"])
        self.assertEqual(outcome["failed_profiles"]["T"],["back_left"])

    def test_no_credit_from_acceptance_conflict(self):
        hypothesis = dict(target=False,accepted=True,scene=True,refusal=None)
        row = dict(task="cup", cell="room", reports={"T":hypothesis})
        with self.assertRaises(ValueError):
            pairs.summarize([row])
        with self.assertRaises(ValueError):
            pairs.summarize([row,row])

    def test_temporal_boundary(self):
        camera = depth.Camera((.002, -.235, 1.475), (1., -.235, 1.475), 96, 64, 140.)
        size = camera.height, camera.width
        recent = optics.Frame(camera, np.full(size, 1000, np.uint16))
        similar = optics.Frame(camera, np.full(size, 1002, np.uint16))
        shifted = optics.Frame(camera, np.full(size, 1007, np.uint16))
        blank = optics.Frame(camera, np.zeros(size, np.uint16))
        self.assertAlmostEqual(fusion.motion_check(recent, similar)[0], .002)
        with self.assertRaisesRegex(depth_pose.Unseen, "background_motion"):
            fusion.motion_check(recent, shifted)
        with self.assertRaisesRegex(depth_pose.Unseen, "no_static_reference"):
            fusion.motion_check(recent, blank)
        with self.assertRaises(ValueError):
            fusion.motion_check(recent, optics.Frame(home_view.calibration("left"),
                                                       np.zeros((384, 512), np.uint16)))

    def test_consistency_and_clutter(self):
        a = dict(home_layout.nominal("block"), neighbors=[[.13, .11, .0]])
        b = dict(a, x=a["x"]+.003, neighbors=[[.134, .12, .0], [.23, -.14, .0]])
        self.assertTrue(fusion.consistent(a, b))
        self.assertFalse(fusion.consistent(a, dict(b, x=b["x"]+.119)))
        self.assertFalse(fusion.consistent(a, dict(b, z=b["z"]+.015)))
        out = fusion.clutter_union([a, b])
        self.assertAlmostEqual(out["neighbors"][1][0], .233)
        self.assertEqual(out["clutter"], 2)
        self.assertEqual(len(a["neighbors"]), 1)

    def test_panel_union(self):
        panel = dict(sign=-1, inner=.54, clear=.53, start=.25, end=1.3, near=.34,
                     height=1.1, high=1.08, bounded=True, points=32)
        other = dict(panel, inner=.547, clear=.536, start=.23, height=1.65, bounded=False)
        f = fusion.Fit(None, np.empty((0, 3)), None, "not_seen")
        with patch.object(fusion.side_view, "panels", side_effect=[[panel], [other]]):
            room = fusion.panel_union([f, f], home_layout.nominal("bin"))
        merged = room["observed_sides"][0]
        self.assertEqual(merged["start"], .23)
        self.assertEqual(merged["clear"], .53)
        self.assertEqual(merged["height"], 1.65)
        self.assertFalse(merged["bounded"])
        with patch.object(fusion.side_view, "panels", side_effect=[[panel], [dict(other, inner=.61)]]):
            with self.assertRaisesRegex(depth_pose.Unseen, "panel_conflict"):
                fusion.panel_union([f, f], home_layout.nominal("bin"))

    def test_same_optical_model(self):
        world = dict(home_layout.nominal("cup"), x=.504, y=.103, z=.846)
        case = dict(mode="A", camera_mount="right", task="cup", seed=611)
        _, model, data, _ = home_view.initial(case, world)
        sensor = depth.Synthetic(home_view.calibration("right"), 611)
        expected = optics._moving(model, data, sensor, 0.)
        observed = reverse.raster(model, data, sensor, 0., .20, 10., 0.)
        np.testing.assert_array_equal(expected, observed)
        reverse_depth = reverse.raster(model, data, sensor, 0., -.20, -10., 0.)
        self.assertFalse(np.array_equal(expected, reverse_depth))
        result = pairs.screen(dict(case, cell="fixture", room_spec=world), "nominal")
        self.assertEqual(set(result["reports"]), set(fusion.METHODS))
        self.assertTrue(result["reports"]["T"]["target"])
        self.assertTrue(result["reports"]["TV"]["target"])


if __name__ == "__main__":
    unittest.main()
