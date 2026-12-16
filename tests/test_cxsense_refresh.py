"""No raycasting or physics. Decisions must be functions of depth and nominal camera."""
import csv
from pathlib import Path
import tempfile
from copy import deepcopy
from io import StringIO
from math import pi
import unittest
from unittest.mock import patch

import numpy as np

from cxsense import fixture_store, fresh, optics, refresh, study
from robot import depth, depth_pose, home_layout, home_view


def exposure(image=None):
    camera = depth.Camera((0., 0., .8), (1., 0., .8), width=64, height=48, f=100.)
    if image is None:
        image = np.full((48, 64), 1000, dtype=np.uint16)
    return optics.Frame(camera, image)


def decision_mock(name):
    value = "changed" if name in refresh.VISIBLE else "unknown" if name == "outage" else "pass"
    reading = dict(result=value, reason="mock", wall_s=.022, cpu_s=.018)
    return dict(F=dict(reading), D=dict(reading), V=value, N="pass", frame="fresh-"+name)


def synthetic_row():
    records = {name: decision_mock(name) for name in refresh.EXPOSURES}
    camera = home_view.calibration("right")
    records["outage"]["frame"] = study.digest(bytes(camera.width*camera.height*2))
    for name in refresh.LATE:
        records[name] = dict(records["repeat"], alias="repeat")
    return dict(task="block", cell="nominal", seed=71, refusal=None, estimate="pose", image="origin",
                state="stowed", room="world", changes=dict.fromkeys(refresh.VISIBLE),
                scenarios=records)


class PixelTests(unittest.TestCase):
    def test_isolated_outlier_is_clipped_and_uniform_patch_has_both_signs(self):
        first = exposure()
        self.assertEqual(fresh.direct(first, first)["result"], "pass")
        for magnitude in (950, 1050):
            image = first.image.copy()
            image[20, 25] = magnitude
            one = fresh.direct(first, exposure(image))
            self.assertLess(one["peak"], 1.)
            self.assertEqual(one["result"], "pass")
            image[20:25, 25:30] = magnitude
            patch = fresh.direct(first, exposure(image))
            self.assertEqual(patch["result"], "changed")
            self.assertAlmostEqual(patch["peak"], 20.)
        self.assertTrue(np.all(first.image == 1000))

    def test_unknown_is_neither_a_change_nor_evidence_of_free_space(self):
        first = exposure()
        image = first.image.copy()
        image[:7, :7] = 0
        image[10:20, 10:20] = 800
        r = fresh.direct(first, exposure(image))
        self.assertEqual((r["result"], r["reason"], r["most_lost"]), ("unknown", "local_gap", 49))
        image[:] = 0
        self.assertEqual(fresh.direct(first, exposure(image))["reason"], "few_pairs")
        self.assertEqual(fresh.direct(exposure(image), first)["reason"], "few_pairs")
        image[::2] = 1000
        self.assertEqual(fresh.direct(first, exposure(image))["reason"], "coverage")
        image[:] = 1000
        image[::4, ::4] = 0
        self.assertEqual(fresh.direct(first, exposure(image))["result"], "pass")
        image[:7, :7] = 3001
        self.assertEqual(fresh.direct(first, exposure(image))["reason"], "local_gap")

    def test_projection_ignores_previous_returns_outside_the_crop(self):
        first = exposure()
        image = first.image.copy()
        image[10:20, 10:20] = 2100
        self.assertEqual(fresh.direct(exposure(image), first)["result"], "pass")
        self.assertEqual(fresh.direct(first, exposure(image))["result"], "changed")
        other = depth.Camera((0., 0., .9), (1., 0., .8), width=64, height=48)
        self.assertEqual(fresh.direct(first, optics.Frame(other, image))["reason"], "calibration")


class FitTests(unittest.TestCase):
    def test_parking_shift_and_neighbor_reordering_do_not_move_the_scene(self):
        room = dict(home_layout.nominal("spoon"), neighbors=[[.10, .15, 0.], [.12, -.20, 0.]])
        other = dict(room, x=room["x"]-.07, drive=room["drive"]+.07,
                     neighbors=room["neighbors"][::-1], yaw=room["yaw"]+pi)
        self.assertEqual(fresh.difference(room, other)["result"], "pass")
        self.assertEqual(fresh.difference(room, dict(other, neighbors=[]))["reason"], "clutter")
        wall = dict(other, observed_sides=[dict(sign=1, inner=.45)])
        self.assertEqual(fresh.difference(room, wall)["reason"], "side")
        self.assertEqual(fresh.difference(room, dict(room, yaw=.2))["reason"], "axis")
        self.assertEqual(fresh.difference(room, dict(room, y=.177))["reason"], "center")
        self.assertEqual(fresh.difference(None, room)["result"], "unknown")

    def test_only_calibrated_frames_enter_refit(self):
        first = exposure()
        with patch.object(depth_pose, "estimate", side_effect=depth_pose.Unseen("no_range")) as fit:
            out = refresh.evaluate("block", None, first, first)
            fit.assert_called_once_with("block", first.camera, first.image)
        self.assertEqual(out["V"], "unknown")
        self.assertEqual(out["F"]["refusal"], "no_range")
        self.assertEqual(out["D"]["result"], "pass")
        self.assertEqual(fresh.veto({"result": "unknown"}, {"result": "changed"}), "changed")
        with self.assertRaises(ValueError):
            fresh.veto({"result": "unknown"}, {"result": "guess"})


class StudyTests(unittest.TestCase):
    def test_archived_sensor_bytes_roundtrip_and_order(self):
        camera = home_view.calibration("right")
        sample = np.zeros((camera.height, camera.width), np.uint16)
        first = optics.Frame(camera, sample)
        second = optics.Frame(camera, sample+np.uint16(525))
        directory = Path(__file__).resolve().parents[1]/".local/cxsense"
        directory.mkdir(exist_ok=True, parents=True)
        with tempfile.TemporaryDirectory(dir=directory) as work:
            folder = Path(work)
            order = ("r", "s")
            info = fixture_store.save(folder, first, {"r": second, "s": first}, order)
            row = dict(archive=info, image=first.digest,
                       scenarios={"r": dict(frame=second.digest), "s": dict(frame=first.digest)})
            original, images = fixture_store.load(folder, row, order)
            self.assertEqual(original.digest, first.digest)
            self.assertEqual(images["r"].digest, second.digest)
            with self.assertRaisesRegex(ValueError, "digest"):
                fixture_store.load(folder, row, order[::-1])
            (folder/info["file"]).write_bytes(b"corrupt")
            with self.assertRaisesRegex(ValueError, "Modified"):
                fixture_store.load(folder, row, order)

    def test_target_displacement_preserves_clutter_and_physical_support(self):
        room = dict(home_layout.nominal("plate"), neighbors=[[.10, .146, 0.]], clutter=1)
        for key in ("forward", "lateral"):
            result = refresh.perturb(room, key)
            np.testing.assert_allclose(fresh.neighbors(room), fresh.neighbors(result))
            self.assertAlmostEqual(fresh.difference(room, result)["center_mm"], 20.)
        more = refresh.perturb(room, "can")
        self.assertEqual((more["clutter"], room["clutter"]), (2, 1))
        self.assertEqual(more["neighbors"][-1], [0., -.210, 0.])
        with self.assertRaisesRegex(ValueError, "overlap"):
            refresh.perturb(more, "can")
        with self.assertRaisesRegex(ValueError, "support"):
            refresh.perturb(dict(room, wall=.61), "forward")

    def test_late_records_must_match_repeat_including_decision(self):
        row = synthetic_row()
        ref = {("block", "nominal", "S"): row}
        refresh.verify(row, row, ref)
        output = StringIO()
        refresh.export([row], output)
        output.seek(0)
        reads = list(csv.DictReader(output))
        self.assertEqual(len(reads), 10)
        self.assertTrue(all(None not in r and None not in r.values() for r in reads))
        self.assertEqual(sum(r["alias"] == "repeat" for r in reads), 2)
        self.assertFalse(reads[-1]["D_cpu_s"])
        tampered = deepcopy(row)
        tampered["scenarios"]["late_lateral"]["frame"] = "peeking"
        with self.assertRaisesRegex(ValueError, "post-check"):
            refresh.verify(tampered, row, ref)

    def test_unknowns_cost_detection_credit_and_thresholds_are_inclusive(self):
        rows = [synthetic_row() for _ in range(40)]
        for row in rows[:4]:
            row["scenarios"]["can"]["D"]["result"] = "unknown"
        for row in rows[:2]:
            row["scenarios"]["repeat"]["D"]["result"] = "changed"
        self.assertTrue(refresh.gate(rows, .05)["retain"])
        self.assertEqual(refresh.counts(rows, "can", "D")["changed"], 36)
        rows[4]["scenarios"]["can"]["D"]["result"] = "unknown"
        rows[2]["scenarios"]["repeat"]["D"]["result"] = "unknown"
        rows[3]["scenarios"]["outage"]["D"]["result"] = "pass"
        self.assertEqual(refresh.gate(rows, .05001)["failures"], ["can", "outage", "false_pause", "cpu"])
        self.assertEqual(refresh.gate(rows[6:], .01)["failures"], ["few_initial_estimates"])


if __name__ == "__main__":
    unittest.main()
