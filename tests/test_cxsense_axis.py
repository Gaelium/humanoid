"""Mug fit, optical boundaries and comparison checks without scene rendering."""
import csv
from io import StringIO
from math import pi
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from cxsense import axis, rim, study
from robot import depth_pose, home_layout


def points():
    return np.stack([np.linspace(0., length, 32) for length in (.077, .077, .095)], axis=-1)


def fit(theta, x=.84, y=.1, d=.077):
    return np.array((x, y)), (d, d, .095), theta


class RimTests(unittest.TestCase):
    def setUp(self):
        self.scene = depth_pose.Scene(task="mug", cloud=points(), table=.78, front=.62,
                                     back=1.35, lip=0., deck_count=100)
        self.frame = SimpleNamespace(camera=None, image=None)

    def test_native_geometry_except_axial_gate(self):
        shape = points()
        with (patch.object(depth_pose, "worktop", return_value=self.scene),
              patch.object(depth_pose, "pieces", return_value=[shape]),
              patch.object(depth_pose, "obstacles", return_value=[[.15, -.12, 0.]]),
              patch.object(rim.side_view, "include", side_effect=lambda _c, _i, room: room)):
            for yaw in (-.76, 0., .76):
                with patch.object(depth_pose, "circular", return_value=fit(yaw)):
                    native, _ = depth_pose.estimate("mug", None, None)
                    for gated in (False, True):
                        observed = rim.body(self.frame, {}, gated=gated)
                        self.assertEqual(study.compact(native), study.compact(observed))
            for yaw in (-pi/2., -.77, .77, 1.4):
                with patch.object(depth_pose, "circular", return_value=fit(yaw)):
                    with self.assertRaisesRegex(depth_pose.Unseen, "no_object"):
                        depth_pose.estimate("mug", None, None)
                    with self.assertRaisesRegex(depth_pose.Unseen, "no_object"):
                        rim.body(self.frame, {}, gated=True)
                    self.assertEqual(rim.body(self.frame, {})["yaw"], yaw)

    def test_rejections_before_orientation_stay_rejected(self):
        for trial, reason in ((fit(1.5, d=.19), "size"), (fit(1.2, x=.23), "position")):
            with (patch.object(depth_pose, "pieces", return_value=[points()]),
                  patch.object(depth_pose, "circular", return_value=trial)):
                for gated in (False, True):
                    note = {}
                    with self.assertRaisesRegex(depth_pose.Unseen, "no_object"):
                        rim.select(self.scene, note, gated=gated)
                    self.assertEqual(note["candidates"][0]["gate"], reason)

    def test_preferred_component_can_change(self):
        data = [points(), points()]
        outputs = [fit(1.), fit(.1, y=.22)]
        notes = []
        for gated in (True, False):
            note = {}
            with (patch.object(depth_pose, "pieces", return_value=data),
                  patch.object(depth_pose, "circular", side_effect=outputs)):
                rim.select(self.scene, note, gated=gated)
            notes.append(note)
        rec = dict(accepted=True, refusal=None)
        result = axis.describe(rec, rec, *notes)
        self.assertEqual((result["cause"], result["old"], result["new"]), ("winner_changed", 1, 0))

    def test_stem_refusal_remains_unknown(self):
        missing = SimpleNamespace(camera=SimpleNamespace(cloud=lambda _: np.empty((0, 3))), image=None)
        room = home_layout.nominal("mug")
        calls = []
        def acquire():
            calls.append(True)
            return missing
        note = {}
        with self.assertRaisesRegex(depth_pose.Unseen, "stem_unknown"):
            rim.direct(missing, room, note, acquire)
        self.assertTrue(note["second"])
        self.assertEqual(calls, [True])
        with patch.object(rim, "body", side_effect=depth_pose.Unseen("no_object")):
            with self.assertRaisesRegex(depth_pose.Unseen, "no_object"):
                rim.estimate("mug", missing, acquire)
        self.assertEqual(calls, [True])

    def test_non_mug_control(self):
        control = home_layout.nominal("plate")
        with patch.object(rim.policy, "estimate", return_value=(control, {})) as base:
            room, _ = rim.estimate("plate", self.frame)
        base.assert_called_once_with("plate", (self.frame,), baseline=True)
        self.assertIs(room, control)


class AxisStudyTests(unittest.TestCase):
    def test_attribution_requires_actual_angle_rejection(self):
        a = dict(refusal="no_object", accepted=False)
        ok = dict(refusal=None, accepted=True)
        note = dict(candidates=[dict(gate="axis")])
        relaxed = dict(note, selected=0)
        self.assertEqual(axis.describe(a, ok, note, relaxed)["cause"], "angle_only")
        self.assertEqual(axis.describe(a, a, note, note)["cause"], "no_eligible_geometry")
        self.assertEqual(axis.describe(a, a, note, relaxed)["cause"], "angle_then_layout")
        note["candidates"][0]["gate"] = "size"
        with self.assertRaisesRegex(ValueError, "yaw rejection"):
            axis.describe(a, ok, note, relaxed)

    def test_source_and_archive_join(self):
        old = axis.archived()
        self.assertEqual(len(old), 240)
        seed = old["table", -135, "S"]
        row = dict(layout="table", offset=-135, seed=int(seed["seed"]),
                   frames=dict(R=seed["R_sha256"], R2=seed["R2_digest16"], L=seed["L_digest16"]),
                   methods={m: dict(accepted=False, refusal="no_object", correct=False, target=False)
                            for m in axis.CONTROLS})
        axis.control_check(old, row)
        row["methods"]["B"]["target"] = True
        with self.assertRaisesRegex(ValueError, "Control score"):
            axis.control_check(old, row)
        row["frames"]["R"] = "changed"
        with self.assertRaisesRegex(ValueError, "frame"):
            axis.control_check(old, row)

    def test_signed_target_and_axial_fit_are_different(self):
        room = home_layout.nominal("mug")
        world = dict(room, shape="variant")
        stats = dict(accepted=True)
        rec = axis.score(world, {"first": (room, stats), "flipped": (dict(room, yaw=room["yaw"]+pi), stats)})
        self.assertTrue(rec["first"]["pose"])
        self.assertFalse(rec["first"]["target"])
        self.assertTrue(rec["flipped"]["target"])

    def test_candidate_export(self):
        row = dict(layout="desk", offset=0, seed=3, cause="angle_only", old=None, new=0,
                   candidates=[dict(gate="axis", axis_deg=-65.)])
        output = StringIO()
        axis.export([row], output, True)
        rec, = csv.DictReader(StringIO(output.getvalue()))
        self.assertEqual((rec["cause"], rec["gate"], rec["axis_deg"]), ("angle_only", "axis", "-65.0"))

    def test_gate_refuses_regressions_and_slow_observations(self):
        scores = {k: dict(wrong_target=0, second=10, cpu_s=dict(p95=.045), extra_s=dict(p95=.035))
                  for k in ("U", "UT", "UV")}
        pairs = {k: dict(gains=5, losses=0) for k in ("B->U", "UT->UV")}
        self.assertTrue(all(axis.gates(scores, pairs).values()))
        pairs["B->U"]["losses"] = 1
        scores["UV"]["extra_s"]["p95"] = .080
        self.assertFalse(any(axis.gates(scores, pairs).values()))
        pairs["B->U"]["losses"] = 0
        scores["U"]["wrong_target"] = 1
        self.assertFalse(axis.gates(scores, pairs)["single_candidate"])


if __name__ == "__main__":
    unittest.main()
