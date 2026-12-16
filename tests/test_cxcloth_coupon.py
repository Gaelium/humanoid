"""Synthetic geometry and interval decisions. No physical observations."""
import csv
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from cxcloth.coupon import PUCKS, HEIGHT, FIELDS, SITES, analyze, interval, schedule, template


def readings():
    output = []
    for key in schedule(6):
        site, turn, condition, puck = key
        z = HEIGHT[condition]+{"light": .6, "medium": .35, "heavy": .15}[puck]
        output.append(dict(zip(FIELDS, (*key, "observed", PUCKS[puck].mass, .05, z, z+.02, .03))))
    return output


class CouponChecks(unittest.TestCase):
    def test_dimensions(self):
        for expected_mm, puck in zip((7.8, 11.6, 15.4), PUCKS.values()):
            self.assertAlmostEqual(puck.height, expected_mm)
            self.assertLess(abs(puck.reference_load-puck.target_mN), .5)
        self.assertAlmostEqual(sum(p.volume for p in PUCKS.values()), 8580.8)

    def test_blank_template(self):
        local = Path(".local/cxcloth")
        local.mkdir(exist_ok=True, parents=True)
        with TemporaryDirectory(dir=local) as temp:
            for site in SITES:
                path = Path(temp)/f"sheet_{site}.csv"
                template(site, path)
                with path.open() as f:
                    result = analyze(list(csv.DictReader(f)))
                self.assertEqual(result["scheduled"], 30)
                self.assertEqual(result["stack"]["decision"], "unresolved")
                self.assertEqual(result["single"]["usable"], 0)
                with self.assertRaises(FileExistsError):
                    template(site, path)

    def test_unknown_or_inaccurate_never_credits(self):
        sample = readings()
        for field, value in (("status", "stop"), ("left_mm", "unknown"), ("right_mm", "nan"),
                             ("mass_bound_g", .3), ("mass_g", 0), ("height_bound_mm", .12),
                             ("height_bound_mm", 0.), ("right_mm", 3.)):
            row = dict(sample[0], **{field: value})
            self.assertIsNone(interval(row))
        sample[-1]["status"] = "stop"
        self.assertEqual(analyze(sample)[sample[-1]["condition"]]["decision"], "unresolved")
        with self.assertRaises(ValueError):
            analyze(sample[:-1])

    def test_geometry_and_reversal(self):
        data = readings()
        for row in data:
            if row["condition"] == "stack" and row["puck"] == "heavy":
                row["left_mm"] -= .5
                row["right_mm"] -= .5
        report = analyze(data)
        self.assertEqual(report["single"]["decision"], "plane_below_heavy_surface")
        self.assertEqual(report["stack"]["decision"], "plane_above_heavy_surface")
        data[0].update(left_mm=2., right_mm=2.)
        self.assertEqual(analyze(data)["single"]["decision"], "reject_monotone_profile")
        data = readings()
        next(r for r in data if r["condition"] == "stack" and r["puck"] == "heavy").update(
            left_mm=8.75, right_mm=8.75)
        self.assertEqual(analyze(data)["stack"]["decision"], "unresolved")
