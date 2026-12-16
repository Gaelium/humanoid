"""Cost reconciliation, purchase quantities and conditional stock-frame checks."""
from decimal import Decimal as D
import unittest

from hardware.cx_cost import audit, frame_option, reassess


class Reassessment(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.report = reassess.report()
        cls.ledger = reassess.unique(cls.report["bridge"], "ref")
        cls.items = {
            case: reassess.unique((r for r in cls.report["items"] if r["case"] == case), "id")
            for case in reassess.CASES
        }
        cls.sources = reassess.unique(audit.read("review_sources.csv"), "key")

    def test_each_historical_column_and_scope_normalization(self):
        self.assertEqual(self.report["prior"], dict(
            checkpoint=D("2777.56"), repriced=D("3894.40"),
            fable=D("4859.92"), lean=D("6022.24")))
        self.assertEqual(self.report["normalized_fable_dry"],
                         audit.delivered(D("4296.22") - 287 - 115 + 55, D(220)))
        self.assertEqual(len(self.ledger), 76)
        self.assertEqual({r["id"] for r in audit.read("reference.csv") if D(r["B"])},
                         set(self.ledger))
        for ref, row in self.ledger.items():
            for case, entries in self.items.items():
                mapped = {r["id"] for r in entries.values() if r["ref"] == ref}
                self.assertEqual(set(row["assignments"].split()), mapped)
                self.assertEqual(row[case], sum(entries[k]["usd"] for k in mapped
                                                if entries[k]["phase"] in ("installed", "freight")))

    def test_quantities_include_two_hands_and_independent_stops(self):
        for case, items in self.items.items():
            counts = {r["id"]: r["required"] for r in items.values() if r["phase"] == "installed"}
            self.assertEqual(counts["wrist"] + counts["wrist_extra"], 14)
            self.assertEqual(counts["arms"] + counts["wheels"], 6)
            self.assertEqual(counts["drivers"] + counts["arm_drivers"], 8)
            self.assertEqual(counts["buttons"] + counts["top"], 3)
            for key, amount in dict(lift=2, catch=2, contactors=2, limits=8, skirt=1,
                                    magnets=4, switching=6, wheel_brakes=2, pitch_brakes=2,
                                    alarm=1, relay=1, fast_trip=1, disconnect=1, pendant=1,
                                    fuses=1, charge=1, guide=4, skids=4, caster=1, chain=2,
                                    seats=1, fixed_seal=1, optical=24, bearing=4).items():
                self.assertEqual(counts[key], amount, (case, key))
            self.assertEqual(counts["filament"] + counts["covers"], 5)
            self.assertEqual(counts["post_nut"], 44)
            self.assertEqual(counts["base_nut"], 2 * counts["brackets"] + 8)
            self.assertEqual(items["post_nut"]["buy"], 50)
            self.assertEqual(items["optical"]["buy"], 25)
            self.assertEqual(items["bearing"]["buy"], 4 if case == "conservative" else 10)
            self.assertGreaterEqual(items["brakeflex"]["buy"] + items["stepflex"]["buy"], 20)
            for key in ("signals", "handflex"):
                self.assertEqual(items[key]["buy"], 20)

    def test_three_scope_matched_dry_estimates(self):
        for case, parts in zip(reassess.CASES, (
            ("4586.45", "366.92", "189", "5142.37"),
            ("4781.46", "382.52", "217", "5380.98"),
            ("5473.81", "437.90", "266", "6177.71"),
        )):
            dry = self.report["cases"][case]["dry"]
            self.assertEqual([dry[k] for k in ("goods", "tax", "freight", "total")],
                             list(map(D, parts)))
        self.assertEqual(self.report["family"]["brakes and stops"]["delta_fable"], 359)

    def test_installed_and_separate_cash_do_not_overlap(self):
        for case, entries in self.items.items():
            totals = self.report["cases"][case]
            goods = totals["pretax"]["installed"]
            self.assertEqual(sum(totals["basis"].values()), goods)
            self.assertEqual(sum(r[case] for r in self.ledger.values()),
                             goods + totals["dry"]["freight"])
            self.assertEqual(totals["headroom"], audit.TARGET - totals["dry"]["total"])
            self.assertIsNone(totals["qualified_household_usd"])
            self.assertEqual(sum(self.ledger[k][case] for k in ("n22", "n23", "n26")), 0)
            self.assertEqual(totals["pretax"]["tools"], 260)
            self.assertEqual(totals["pretax"]["contingency"], 200)
            self.assertEqual(totals["first_without_tools_spares_or_rework"],
                             audit.delivered(goods + totals["pretax"]["prototype"],
                                             totals["dry"]["freight"] +
                                             totals["pretax"]["prototype_shipping"])["total"])
            for r in entries.values():
                self.assertGreaterEqual(r["residual_units"], 0)
                if r["basis"] == "listing":
                    self.assertTrue(r["source"].startswith("https://") and r["checked_utc"])
        self.assertIn("wet", self.report["excluded"])
        self.assertIn("mobile_stop", self.report["excluded"])
        self.assertIn("Stereolabs ZED Mini", self.report["supplied"])

    def test_no_second_inhibit_or_branch_fuse_budget(self):
        expected = self.items["expected"]
        self.assertEqual(expected["fast_trip"]["usd"] + expected["disconnect"]["usd"], 39)
        self.assertEqual(self.ledger["c22"]["expected"], 2 * 60 + 177 + 39)
        self.assertEqual(self.ledger["n14"]["expected"], 34 + 35 + 20)
        self.assertEqual(self.ledger["c19"]["expected"], 18 + 40 + 6 * 4 + 38)
        self.assertEqual(self.ledger["c20"]["expected"], D("381.76"))
        self.assertEqual(self.ledger["c46"]["expected"], 2 * 18 + 2 * 43)

    def test_reject_incomplete_or_invalid_purchases(self):
        rules = reassess.unique(audit.read("reassessment.csv"), "id")
        for error, message in ((dict(buy="43"), "Insufficient"),
                               (dict(buy="44"), "complete pack"),
                               (dict(required="1.5"), "Invalid count"),
                               (dict(required="2/4"), "Invalid quantity"),
                               (dict(expected="0"), "Bad unit price")):
            with self.assertRaisesRegex(ValueError, message):
                reassess.evaluate(dict(rules["post_nut"], **error), "expected",
                                  {}, {}, self.sources)
        with self.assertRaisesRegex(ValueError, "duplicate"):
            reassess.unique([rules["post_nut"]] * 2, "id")

    def test_commodity_tube_screen_charges_full_sticks_and_shipping(self):
        result = frame_option.report()
        geom = result["mechanics"]
        post = geom["post"]
        self.assertLess(post["net_x_cm4"], post["gross_cm4"])
        self.assertGreater(min(post["net_x_cm4"], post["net_y_cm4"]), 13.478)
        self.assertLess(geom["pair_mass_change_kg"], 0)
        self.assertGreater(min(geom["spare_mm_per_five_foot_stick_after_3mm_kerfs"].values()), 0)
        self.assertLess(geom["link_stiffness_ratio"], 1)
        for case in ("economical", "expected"):
            variant = result[case]
            self.assertFalse(variant["validated_equivalent"])
            self.assertEqual(variant["reference"], self.report["cases"][case]["dry"])
            stock = variant["additions"]
            self.assertEqual(stock["square_post"]["usd"] + stock["backer"]["usd"], D("77.90"))
            self.assertEqual(stock["square_arm"]["usd"], D("10.60"))
            owner = variant["scenarios"]["posts_links_owner_finishing"]
            self.assertEqual(owner["dry"]["total"],
                             D("4963.78" if case == "economical" else "5202.39"))
            self.assertEqual(owner["displaced"], ["mast", "post_nut", "links", "finish_hand"])
            self.assertEqual(owner["dry"]["freight"], variant["reference"]["freight"] + 32)
            self.assertEqual(owner["headroom"] + 32,
                             owner["parcel_and_any_other_after_tax_cost_ceiling"])
            paid = variant["scenarios"]["posts_links"]
            self.assertEqual(paid["dry"]["total"] - owner["dry"]["total"], D("92.88"))
        with self.assertRaises(ValueError):
            frame_option.section(40, 21)
        with self.assertRaises(ValueError):
            frame_option.paths(self.report["items"], self.sources, "expected", D("-1"))


if __name__ == "__main__":
    unittest.main()
