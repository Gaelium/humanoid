"""Cost scope and decision table: arithmetic on tracked data files, no simulation."""
import json
import unittest
from decimal import Decimal as D

import bodies
from bodies import cost, table


def run(body, index, delivered, **extra):
    r = dict(format="run/1", source="sim", request=dict(set="dev", index=index, task="cup", cell="same", familiar=index % 2 == 0),
             controller="known", options={}, body=body, hand="broad", condition=dict(name="none"), delivered=delivered,
             strict=delivered, refusal=None, metrics={})
    return json.dumps(dict(record=dict(runs=[dict(r, **extra)])))


class Cost(unittest.TestCase):
    def test_earlier_totals_are_reproduced_first(self):
        self.assertEqual(cost.earlier()[0], cost.OLD)

    def test_scope_covers_every_earlier_line_once(self):
        old, scope = cost.earlier()[1], cost.read("scope.csv")
        ids = [r["id"] for r in scope]
        self.assertEqual(len(ids), len(set(ids)))
        self.assertLessEqual(set(old), set(ids))
        self.assertLessEqual(set(ids) - set(old), {r["id"] for r in cost.read("prices.csv")})
        for r in scope:                         # the reference body keeps the quantities of the earlier bill
            self.assertEqual(D(r["outboard155"]), old[r["id"]]["buy"] if r["id"] in old else 0)
        hand = [r for r in scope if r["group"] == "hand"]
        for r in hand:                          # one hand for all
            self.assertEqual(len({r[b] for b in bodies.BODIES}), 1, r["id"])

    def test_bridge_adds_up(self):
        b = cost.bridge()
        self.assertAlmostEqual(b["start"] + b["servos_repriced_with_tax"] + b["duty_now_explicit"], b["common_scope"], delta=D("0.02"))

    def test_every_line_is_classed(self):
        for body in bodies.BODIES:
            for r in cost.lines(body):
                with self.subTest(body=body, line=r["id"]):
                    self.assertIn(r["basis"], ("listing", "maker_bill", "carried", "estimate"))
                    if r["basis"] in ("listing", "maker_bill"):
                        self.assertTrue(r["link"].startswith("https://") and r["checked"])
            t = cost.total(body)
            self.assertAlmostEqual(sum(t["groups"].values()), t["goods"] + t["freight"], delta=D("0.10"))
            self.assertAlmostEqual(t["with_reserve"], t["delivered"] * D("1.1"), delta=D("0.01"))

    def test_a_new_hand_replaces_the_common_one(self):
        t = cost.total("outboard155")
        same = cost.total("outboard155", hand_usd=t["groups"]["hand"])
        self.assertAlmostEqual(same["goods"], t["goods"], delta=D("0.01"))


class Table(unittest.TestCase):
    def test_empty_until_the_comparison_ran(self):
        t = table.build()
        self.assertEqual((t["recommend"], t["why"]), (None, table.WAITING))
        self.assertTrue(all(r["success"] is None for r in t["rows"].values()))

    def test_rule(self):
        row = lambda rate, usd: dict(rate=rate, delivered_usd=usd, with_reserve=1.1 * usd)
        a, b = row(.90, 5400.), row(.85, 4500.)
        self.assertEqual(table.rule(dict(a=a, b=b), 5, 5000)[0], "b")
        self.assertIsNone(table.rule(dict(a=a, b=row(.84, 4500.)), 5, 5000)[0])
        self.assertIsNone(table.rule(dict(a=a, b=row(.89, 4600.)), 5, 5000)[0])      # 5,060 with the reserve
        self.assertEqual(table.rule(dict(a=a, b=b, c=row(.86, 3000.)), 5, 5000)[0], "c")
        self.assertIsNone(table.rule(dict(a=row(.80, 3000.), b=row(.79, 4000.)), 5, 5000)[0])
        self.assertIsNone(table.rule(dict(a=a, b=dict(b, rate=None)), 5, 5000)[0])

    def test_success_needs_the_same_requests_and_controller(self):
        lines = [run(b, k, delivered=k < 3) for b in bodies.BODIES for k in range(4)]
        t = table.build(list(table.runs(lines)))
        self.assertEqual(t["rows"]["xlerobot"]["success"]["delivered"], [3, 4])
        self.assertEqual(t["rows"]["xlerobot"]["success"]["familiar"], [2, 2])
        self.assertEqual(t["recommend"], None)                  # equal success: the cheapest is itself the best
        with self.assertRaises(ValueError):
            table.build(list(table.runs(lines[:-1])))
        with self.assertRaises(ValueError):
            table.build(list(table.runs(lines[:-1] + [run("xlerobot", 3, False, controller="camera")])))
        with self.assertRaises(ValueError):
            table.build(list(table.runs(lines + lines[:1])))


if __name__ == "__main__":
    unittest.main()
