"""Tests for the plate observer analysis. No Fable imports, simulator runs or hardware."""
import csv
from io import StringIO
from types import SimpleNamespace
import unittest

import numpy as np

from cxsense import plate_panel as study
from cxsense import reactions, sampling
from robot.depth_pose import Unseen


def pulse():
    v = np.zeros((2400, len(reactions.COLUMNS)))
    v[:, 0] = 9.81
    v[101, 0] += 40.  # Before startup exclusion.
    v[1305, 0] += 12.
    v[1250:2100, 5:7] = 6.
    v[:, 9:11] = .025
    for j in range(4):
        v[1300+20*j:2100, 1+j] = 10.+j
    info = reactions.analyze(v, 1.)
    info.update(take_s=1900*sampling.DT, release_s=2100*sampling.DT)
    return v, info


def panel():
    def row(cell, profile):
        pads = {name: dict(peak_N=i+1.) for i, name in enumerate(reactions.PAD)}
        value = 8. if profile == "native" else 6.
        return dict(cell=cell, profile=profile, executed=1, passed=1, credited=1, events=[], stage="complete",
                    sampled=dict(support=dict(peak_N=value), pads=pads))
    return {k: {p: row(k, p) for p in study.PROFILES} for k in study.CELLS}


class SignalTests(unittest.TestCase):
    def test_absolute_clock_and_partial_last_period(self):
        a = np.array([1., 6., 5., 4., 9., 11.])
        np.testing.assert_array_equal(sampling.phases(a, 4, 3), [11., 5., 4., 9.])
        with self.assertRaises(ValueError):
            sampling.phases(a, 8, 3)

    def test_total_and_contiguous_durations_and_half_width(self):
        a = np.array([0., 4., 8., 4., 0., 6., 0., 4., 0.])
        self.assertEqual(sampling.half_width(a), .75)
        self.assertIsNone(sampling.half_width(0.*a))
        self.assertEqual(sampling.widths(a, 3.), dict(total_ms=1.25, longest_ms=.75, intervals=3))
        self.assertEqual(sampling.widths(a, 4.), dict(total_ms=.5, longest_ms=.25, intervals=2))
        self.assertEqual(sampling.widths(a, 8.), dict(total_ms=0., longest_ms=0., intervals=0))

    def test_peak_and_phase_dependence_of_impulse(self):
        values, q = pulse()
        out = sampling.analyze(values, 1., q)
        r = out["rates"]
        self.assertEqual(set(r), {str(v) for v in sampling.HZ})
        self.assertEqual(r["200"]["phases"], 20)
        self.assertEqual(r["200"]["direct"]["over10"], 1)
        self.assertEqual(r["200"]["direct"]["within90"], 1)
        self.assertEqual(r["200"]["mean"]["over10"], 0)
        self.assertAlmostEqual(r["200"]["mean"]["max_N"], .6)
        self.assertEqual(r["4000"]["mean"], r["4000"]["direct"])
        self.assertEqual(r["4000"]["direct"]["over10"], 1)
        support = out["support"]
        self.assertAlmostEqual(support["peak_N"], 12.)
        self.assertEqual(support["over10"]["total_ms"], .25)
        self.assertEqual(support["half_width_ms"], .25)
        self.assertEqual(support["paired_a_ms"], 17.5)
        self.assertEqual(support["paired_b_ms"], 27.5)
        self.assertEqual(support["lead_ms"], 135.)
        self.assertEqual(support["gap_a_mm"], 25.)
        self.assertEqual(out["pads"]["al"]["at_first_mm"], 25.)
        self.assertEqual(out["pads"]["br"]["first_ms"], 27.5)
        self.assertEqual(out["pads"]["br"]["over12_ms"], 185.)
        self.assertEqual(out["pads"]["bl"]["over12_ms"], 0.)

    def test_average_total_load_before_clipping(self):
        force = np.zeros(2400)
        force[1500] = 21.
        measured = sampling.observe_rates(force, 10.)
        self.assertEqual(measured["200"]["mean"]["max_N"], 0.)
        self.assertEqual(measured["200"]["direct"]["max_N"], 11.)

    def test_mismatch_and_missing_contacts(self):
        v, q = pulse()
        v[:2100, 1] = 0.
        out = sampling.analyze(v, 1., q)
        self.assertIsNone(out["pads"]["al"]["first_ms"])
        self.assertIsNone(out["support"]["paired_a_ms"])
        self.assertIsNone(out["support"]["lead_ms"])
        q["phase_offsets"][5]["peak_N"] += 1.
        with self.assertRaisesRegex(ValueError, "all-phase"):
            sampling.analyze(v, 1., q)
        with self.assertRaisesRegex(ValueError, "grip timing"):
            sampling.analyze(v, 1., dict(q, take_s=q["release_s"]))
        with self.assertRaises(ValueError):
            sampling.extract(None, {"readings": {"trace": {"file": "../artifact.npz"}}})


class PanelTests(unittest.TestCase):
    def test_controls_and_no_ground_truth_in_planner_inputs(self):
        self.assertEqual(len(study.jobs()), 8)
        self.assertNotIn("room", study.CELLS)
        brief = dict(task="plate", mode="M", seed=0, load_audit=True)
        for key, val in (("world", {}), ("cell", "same"), ("seed", 17), ("load_audit", False)):
            with self.assertRaises(ValueError):
                study.select(None, {**brief, key: val}, None)

        def no_image(task, camera, image, sides):
            self.assertEqual((task, camera, image, sides), ("plate", 9, 10, True))
            raise Unseen("no_object")

        sight = SimpleNamespace(estimate=no_image)
        room, plan, info = study.select(sight, brief, SimpleNamespace(camera=9, image=10))
        self.assertIsNone(room)
        self.assertIsNone(plan)
        self.assertEqual(info["events"], ["range_no_object"])

    def test_regression_on_lower_loaded_pad_is_not_hidden_by_maximum(self):
        index = panel()
        self.assertTrue(study.decision(index)["retain"])
        case = index["item"]
        case["slow9"]["sampled"]["pads"]["ar"]["peak_N"] = 2.2
        self.assertTrue(study.decision(index)["retain"])
        case["slow9"]["sampled"]["pads"]["ar"]["peak_N"] = 2.21
        out = study.decision(index)
        self.assertFalse(out["retain"])
        self.assertEqual(out["failures"], ["item/pad_ar"])
        delta = study.deltas(case)
        self.assertEqual(delta["peak_change_N"], -2.)
        self.assertAlmostEqual(delta["pads"]["ar"]["percent_change"], 10.5)

    def test_slow9_must_improve_and_keep_all_completions(self):
        index = panel()
        index["nominal"]["slow9"]["sampled"]["support"]["peak_N"] = 7.1
        self.assertEqual(study.decision(index)["failures"], ["peak_reduction_under_1N"])
        index["nominal"]["slow9"]["sampled"]["support"]["peak_N"] = 10.1
        index["item"]["slow9"]["credited"] = 0
        index["both"]["native"]["executed"] = 0
        self.assertEqual(study.decision(index)["failures"], ["nominal/load", "item/lost_task", "both/refusal"])

    def test_rounding_tolerance_and_exports(self):
        case = panel()["nominal"]
        ref = dict(executed="1", credited="1", passed="1", peak_N="1.234", screen_mm="8.000")
        trial = dict(case["native"], peak_N=1.23449, screen_mm=8.)
        self.assertTrue(study.agreement(trial, ref))
        self.assertFalse(study.agreement(dict(trial, peak_N=1.23451), ref))
        values, q = pulse()
        for row in case.values():
            row.update(sampled=sampling.analyze(values, 1., q), readings=q)
        for label, count in (("pads", 8), ("rates", 4*len(sampling.HZ)), ("csv", 2)):
            output = StringIO()
            study.export({"nominal": case}, label, output)
            output.seek(0)
            records = list(csv.DictReader(output))
            self.assertEqual(len(records), count)
            self.assertTrue(all(None not in r and None not in r.values() for r in records))


if __name__ == "__main__":
    unittest.main()
