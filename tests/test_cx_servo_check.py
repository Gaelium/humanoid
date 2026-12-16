from decimal import Decimal as D
from unittest import TestCase

from hardware.cx_cost import servo_check


class Integration(TestCase):
    def test_replace_only_c01_and_keep_existing_carriage(self):
        info = servo_check.report()
        cases = info["inboard_conditional"]
        self.assertFalse(info["verified_installation"])
        self.assertIsNone(info["uncovered_servo_duty"])
        self.assertIsNone(info["revised_expected_cost"])
        self.assertEqual(cases["economical"]["options"]["mixed"]["delta"],0)
        self.assertEqual(cases["expected"]["options"]["fable_allowance"]["delta"],0)
        self.assertEqual(cases["economical"]["removed_goods"],D("320.68"))
        self.assertEqual(cases["expected"]["removed_goods"],D("364"))
        for r in cases.values():
            q = r["options"]["original_bulk"]
            self.assertEqual(q["subtotal"],D("288.82"))
            self.assertEqual(q["dry_before_extra_checkout_charges"]+q["strict_extra_headroom"],
                             D("4999.99"))
            self.assertEqual(r["existing_motor_freight"],D("52"))
        self.assertTrue(16<cases["economical"]["options"]["original_bulk"]["strict_extra_headroom"]<17)
        self.assertTrue(cases["expected"]["options"]["original_bulk"]["strict_extra_headroom"]<0)

    def test_freshness_is_a_separate_assumption(self):
        t = servo_check.timing()
        self.assertEqual([t[k+"_slack_us"] for k in ("wrist_read","wrist_write","jaw_read","jaw_write")],
                         [70,240,90,110])
        plain,one,two = t["assumptions"]
        self.assertEqual(plain["wrist_us"],[2000,1750,1500,1250,1000,750])
        self.assertEqual(plain["jaw_us"],[750,500])
        self.assertEqual(one["later_than_stress"],3)
        self.assertEqual(two["later_than_stress"],6)
        self.assertEqual(t["motor_counts_at_half_degree"],5.689)
