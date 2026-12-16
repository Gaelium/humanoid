"""Static and archived checks for cxloom03. No simulation or local tapes required."""
import csv
from decimal import Decimal as D
from pathlib import Path
import unittest

import numpy as np

from hardware.cx_cost import loom_guard as guard, loom_motion as motion
from hardware.cx_cost import loom_reach as reach, loom_room as room, rollup


class InstalledTests(unittest.TestCase):
    def test_conditional_route_covers_all_families_once(self):
        report = rollup.summary()
        self.assertIsNone(report["qualified_installed_total"])
        for case, expected in (("economical", "5017.86"), ("expected", "5256.47")):
            row = report["inboard"][case]
            self.assertEqual(row["dry"]["total"], D(expected))
            self.assertEqual(row["added_freight"], D(32))
            self.assertEqual(row["dry"]["total"]-row["with_owner_finishing"], D("92.88"))
            self.assertEqual(sum(row["goods_evidence"].values())+row["dry"]["freight"],
                             sum(row["families"].values()))
            removed = [r["id"] for r in row["changes_before_freight"] if r["usd"] < 0]
            self.assertEqual(len(removed), len(set(removed)))
        total = report["families"][-1]
        for case, cost in total.items():
            if case != "scope":
                self.assertEqual(sum(r[case] for r in report["families"][:-1]), cost)

    def test_cable_order_and_exit_keep_radius_and_enclosure(self):
        r = guard.report()
        self.assertEqual(len(r["runs"]), 5)
        self.assertEqual(len(r["separation_lower_mm"]), 10)
        self.assertGreater(min(r["separation_lower_mm"].values()), 1.)
        for line in r["runs"].values():
            self.assertGreater(line["radius_slack_mm"], 0)
            self.assertGreater(min(line["enclosure_slack_mm"].values()), 3.)
        self.assertLess(r["peak_channel_z_mm"], guard.GUARDS["rear"][5])
        for run in guard.RUNS:
            xyz, length = guard.points(run)
            self.assertGreaterEqual(length, np.linalg.norm(xyz[-1]-xyz[0]))
            self.assertLessEqual(np.linalg.norm(np.diff(xyz, axis=0), axis=1).max(), guard.PITCH+1.e-9)
            np.testing.assert_allclose(xyz[-1, :2], [guard.OUT, guard.LINE], rtol=0, atol=1.e-7)

    def test_cradle_alternatives_and_low_level_rejections(self):
        r = guard.report()
        for name in motion.LAPTOP:
            self.assertGreaterEqual(r["lowest_static_mm"][name], 10.)
        self.assertIn("flat-rear", r["conflicts"])
        self.assertIn("landscape-cover", r["conflicts"])
        test = reach.report()
        first = test["inward_first_contact_rad"]
        self.assertGreater(first["compact_flat"]["41"], first["portrait"]["41"])
        self.assertGreater(first["portrait"]["41"], first["cover"]["41"])
        self.assertGreater(first["cover"]["41"], first["original_post"]["41"])
        for key in ("inboard_lift_350_shoulder_minus_halfpi", "upright_lift_250_shoulder_zero"):
            self.assertGreater(test[key]["original_padded_link_mm"], 0)
            self.assertLess(test[key]["proposed_motor_box_mm"], 0)

    def test_static_and_traversing_box_separators(self):
        off = np.zeros((2, 3))
        box = [-1., -.1, -.2, 1., .1, .2]
        a = motion.prism(box, np.array([np.pi/4]*2), off, 0.)
        b = motion.prism(box, np.array([np.pi/4]*2), off + [.5, -.5, 0.], 0.)
        d, span = motion.prism_bounds(a, b)
        self.assertGreater(d.min(), .50)
        self.assertAlmostEqual(float(span[0]), float(d.min()))
        def lifted(k, src):
            mid, axes, size, pad, _ = src
            frames = np.broadcast_to(np.eye(3), (2, 3, 3)).copy()
            frames[:, :2, :2] = axes
            return room.Solid(k, mid, frames, size, pad)
        exact_span, samples = room.sat(lifted("a", a), lifted("b", b), np.array([0]))
        np.testing.assert_allclose(samples[0], d)
        np.testing.assert_allclose(exact_span, span)
        # Endpoints are both clear but the assembly traverses the first solid.
        c = motion.prism(box, np.array([np.pi/4]*2), np.array([[.5, -.5, 0.], [-.5, .5, 0.]]), 0.)
        d, span = motion.prism_bounds(a, c)
        self.assertGreater(d.min(), 0)
        self.assertLess(span[0], 0)
        between, _ = room.sat(lifted("a", a), lifted("c", c), np.array([0]))
        self.assertLess(between[0], 0)


if __name__ == "__main__":
    unittest.main()
