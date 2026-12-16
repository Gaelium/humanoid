"""Independent BOM reconciliation and dimensional screens. No external clone needed."""
from decimal import Decimal as D
import unittest

from hardware.cx_cost import audit, screen
from robot import package
from scripts import hand_cost, optical_cost


class CostTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = audit.read("bom.csv")
        cls.changes = audit.read("substitutions.csv")
        cls.output = audit.report()

    def test_checkpoint_uses_two_hands_and_unrounded_optical_tier(self):
        base, variants = hand_cost.totals()
        self.assertEqual(audit.money(base["total"]), D("2491.30"))
        self.assertEqual(audit.money(variants["Economy"]["total"]), D("2693.06"))
        optical = optical_cost.replace()["total"]
        self.assertEqual(optical, D("2736.0956"))
        mount = (D(89) / D("5.6") * D(".132") + D(".08") * 20 + 7) * D("1.08")
        final = audit.money(audit.money(optical) + D("29.91") + mount)
        self.assertEqual(final, D("2777.56"))
        self.assertEqual(self.output["historical"]["checkpoint"]["total"], final)

    def test_reference_totals_and_rounding(self):
        source = audit.read("reference.csv")
        self.assertEqual(len({r["id"] for r in source}), 89)
        self.assertEqual(sum(bool(D(r["B"])) for r in source), 76)
        self.assertEqual(sum(bool(r["checkpoint_qty"]) for r in source), 58)
        history = self.output["historical"]
        self.assertEqual([history[k]["expected"]["total"] for k in "RABC"],
                         list(map(D, ["3894.40", "3475.58", "4859.92", "5907.61"])))
        self.assertEqual(history["B"]["low"]["total"], D("3139.73"))
        self.assertEqual(history["B"]["high"]["total"], D("8609.06"))
        self.assertEqual(self.output["fable_B_by_basis"],
                         {"public_listing": D("1409.22"), "guess": D("1202"),
                          "catalogue_estimate": D("1905")})
        with self.assertRaisesRegex(ValueError, "Expected frozen"):
            list(audit.source_rows(audit.ROOT / "reference.csv"))

    def test_every_reference_and_no_silent_substitution(self):
        originals = {r["id"] for r in audit.read("reference.csv") if D(r["B"])}
        for variant in audit.LAYERS:
            chosen = audit.resolve(self.rows, self.changes, variant)
            self.assertEqual({r["ref"] for r in chosen.values() if r["ref"]}, originals)
            self.assertEqual(sum(D(r["qty"]) for r in chosen.values() if r["ref"] == "c01"), 14)
            self.assertEqual(D(chosen["contactors"]["qty"]), 2)
            self.assertEqual(D(chosen["catch"]["qty"]), 2)
            self.assertEqual(D(chosen["guide"]["qty"]), 4)
        with self.assertRaisesRegex(ValueError, "Duplicate"):
            audit.resolve(self.rows + [self.rows[0]], self.changes, "lean")
        with self.assertRaisesRegex(ValueError, "Invalid substitution"):
            audit.resolve(self.rows, self.changes * 2, "lean")

    def test_prices_are_scoped_and_unknowns_stay_unknown(self):
        lean = self.output["dry"]["lean"]
        self.assertEqual(lean["cradle"], dict(goods=D("5329.85"), tax=D("426.39"),
                                                freight=D("266"), total=D("6022.24")))
        self.assertEqual(lean["tethered"]["total"], D("5962.84"))
        self.assertEqual(lean["first_build"]["total"], D("6423.92"))
        self.assertEqual(lean["first_with_tools_and_spares"]["total"], D("6828.81"))
        self.assertEqual(sum(lean["installed_basis"].values()), sum(lean["installed_groups"].values()))
        self.assertIsNone(self.output["qualified_complete_build_cost"])
        self.assertIn("wet", self.output["unknown"])
        for row in self.rows:
            if row["basis"] == "unknown":
                with self.assertRaisesRegex(ValueError, "Unpriced"):
                    audit.extension(row)
                with self.assertRaises(ValueError):
                    audit.check(dict(row, usd="0"))
        for bad in (dict(qty="-1"), dict(usd="NaN"), dict(source=""), dict(usd="0")):
            with self.assertRaises(ValueError):
                audit.check(dict(self.rows[0], **bad))

    def test_every_change_reconciles_to_fable_B(self):
        bridge = self.output["lean_goods_delta_from_B"]
        self.assertEqual(bridge["other"], 0)
        self.assertEqual(bridge["protection"], D("506.50"))
        fable = self.output["historical"]["B"]["expected"]
        lean = self.output["dry"]["lean"]["cradle"]
        self.assertEqual(audit.money(sum(bridge.values())) + fable["goods"], lean["goods"])

    def test_freight_is_untaxed_and_strict_cap_is_enforced(self):
        no_tax = audit.report(D(0))
        self.assertEqual(no_tax["historical"], self.output["historical"])
        self.assertEqual(no_tax["dry"]["lean"]["cradle"]["total"], D("5595.85"))
        stress = self.output["lean_stress"]
        self.assertEqual(stress["freight_plus_100"], D("6122.24"))
        cut = stress["goods_reduction_below_target"]
        case = self.output["dry"]["lean"]["phases"]
        goods = case["repeat"] + case["mobile"]
        self.assertLess(audit.delivered(goods - cut, case["freight"])["total"], audit.TARGET)
        self.assertEqual(audit.delivered(goods - cut + D(".01"), case["freight"])["total"], audit.TARGET)
        with self.assertRaises(ValueError):
            audit.report(D(8))

    def test_lean_cable_savings_and_replacement(self):
        harness = self.output["harness"]
        expected = 52 * D("2.26") + 20 * (D("1.79") + D("4.08"))
        self.assertEqual(harness["lean"]["moving_cables"], expected)
        self.assertEqual(harness["lean"]["fable_B_with_this_harness"], D("5158.99"))
        initial = harness["lean"]["whole_harness"] - harness["finite_life"]["whole_harness"]
        self.assertEqual(initial, D("30.42"))
        self.assertGreater(2 * D("17.59"), initial)  # one full replacement pair


class BuildTest(unittest.TestCase):
    def test_slim_palm_against_protected_checkpoint_sweep(self):
        cases = {b.name: b for b in package.cases(remote=True)}
        lo, hi = ({b.name: b for b in package.servos(u, remote=True)} for u in (-.0035, .0035))
        roll_width = sum(lo[k].size[1] for k in ("rolll", "rollr"))
        sweep = hi["jaw"].hi[1] - lo["jaw"].lo[1]
        actual = screen.palm_screen()
        self.assertAlmostEqual(actual["zero_clearance_width_mm"], (roll_width + sweep) * 1000)
        self.assertAlmostEqual(actual["slim_overhang_each_mm"], lo["rolll"].hi[1] * 1000 - 66)
        self.assertAlmostEqual(actual["slim_width_deficit_mm"], 11.2)
        self.assertAlmostEqual(actual["flat_belt_gap_mm"], 365 + cases["beltcase"].lo[0] * 1000 + 10)

    def test_stroke_deflection_and_deck(self):
        mech = screen.structure()
        self.assertLess(mech["original_stroke"]["bottom_margin_mm"], 15)
        self.assertAlmostEqual(mech["extended_stroke"]["bottom_margin_mm"], 29.6)
        self.assertAlmostEqual(mech["extended_stroke"]["top_margin_mm"], 29.6)
        self.assertAlmostEqual(mech["40-4040C"]["hand_droop_y_mm"], 2.054, places=3)
        self.assertGreater(mech["40-4040C"]["post_plus_rail_kg"], 5)
        self.assertLess(screen.deck()["remaining_broad_face_mm2"], 0)

    def test_electrical_rejection_screens(self):
        power = screen.electrical()
        self.assertAlmostEqual(power["factory_over_servo_limit_V"], .6)
        self.assertGreater(power["servo_stall_sum_A"], 35)
        self.assertAlmostEqual(power["successor_55C_continuous_A"], 16.5)
        self.assertAlmostEqual(power["lift_motor_rpm"], 216)
        self.assertAlmostEqual(power["lean_dynamic_radius_mm"], 73.66)
        self.assertLess(power["free_30ms_mm"], 15)
        self.assertGreater(power["free_50ms_mm"], 15)
