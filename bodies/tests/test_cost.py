"""Cost scope and decision table: arithmetic on tracked data files, no simulation."""
import contextlib
import io
import json
import tempfile
import unittest
from decimal import Decimal as D
from pathlib import Path
from unittest import mock

import bodies
from bodies import cost, decision, model, table
from bodies.tests.test_bodies import compiled
from tests.test_score_verdict import run as judged


def run(body, index, delivered, **extra):
    r = dict(format="run/1", source="sim", request=dict(set="dev", index=index, task="cup", cell="same", familiar=index % 2 == 0),
             controller="known", options={}, body=body, hand="broad", condition=dict(name="none"), delivered=delivered,
             delivered_with_touch=delivered, strict=delivered, refusal=None, executed=True, metrics={})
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
            self.assertEqual(len({r[b] for b in bodies.ROBOTS}), 1, r["id"])

    def test_one_rule_for_every_body(self):
        """What data/rates.json calls the rules, checked on the quantities of every body."""
        rates = cost.rates()
        self.assertEqual(len(rates["rules"]), 5)
        for body in bodies.ROBOTS:
            with self.subTest(body=body):
                buys = {r["id"]: r for r in cost.lines(body)}
                qty = lambda key: buys[key]["qty"] if key in buys else D(0)
                feet = {}
                for key in ("stepflex", "brakeflex", "handflex", "signals"):        # one cable has one shop page
                    if key in buys:
                        feet[buys[key]["link"]] = feet.get(buys[key]["link"], D(0)) + buys[key]["qty"]
                self.assertEqual(len(feet), 3)
                self.assertTrue(all(x >= rates["cable_minimum_ft"] for x in feet.values()), feet)
                self.assertEqual(qty("switching"), qty("magnets") + qty("lift"))
                self.assertEqual(qty("magnets"), qty("wheel_brakes") + qty("pitch_brakes"))
                self.assertEqual(qty("import"), D(int(qty("lift") > 0)))
                self.assertEqual((qty("interfaces"), qty("xle_board")), (1, 0))
        casters = next(r for r in cost.read("scope.csv") if r["id"] == "caster")
        self.assertEqual(int(casters["aharobot"]), 2 if model.number("aharobot", "caster_half_m") else 1)
        arm_brakes = next(r for r in cost.read("scope.csv") if r["id"] == "pitch_brakes")
        with bodies.using("xlerobot"):
            names = compiled("xlerobot").names
        self.assertEqual(int(arm_brakes["xlerobot"]), sum("brake" in n for n in names))         # paid for and carried

    def test_yuan_at_a_dated_rate(self):
        rates, new = cost.rates(), {r["id"]: r for r in cost.read("prices.csv")}
        self.assertRegex(rates["rmb_date"], r"^2026-12-\d\d$")
        self.assertIn(rates["rmb_date"], rates["rmb_link"])
        self.assertIn(f"{rates['rmb_per_usd']}", rates["rules"][0])
        yuan = [r for r in cost.lines("aharobot") if r.get("rmb")]
        self.assertEqual(len(yuan), 7)
        for r in yuan:
            self.assertEqual(new[r["id"]]["unit_usd"], "", r["id"])         # one price, not two that can drift apart
            self.assertEqual(r["unit_usd"], cost.cents(D(r["rmb"]) / D("6.7065")))

    def test_bridge_adds_up(self):
        b = cost.bridge()
        self.assertAlmostEqual(b["start"] + b["repriced_with_tax"] + b["duty_now_explicit"], b["common_scope"], delta=D("0.02"))

    def test_every_line_is_classed(self):
        for body in bodies.ROBOTS:
            for r in cost.lines(body):
                with self.subTest(body=body, line=r["id"]):
                    self.assertIn(r["basis"], ("listing", "maker_bill", "carried", "estimate"))
                    self.assertRegex(r["checked"], r"^20\d\d-\d\d-\d\d")
                    self.assertEqual(r["confirmed"], r["basis"] == "listing")
                    if r["basis"] in ("listing", "maker_bill"):
                        self.assertTrue(r["link"].startswith("https://") and r["checked"])
            t = cost.total(body)
            self.assertAlmostEqual(sum(t["groups"].values()), t["goods"] + t["freight"], delta=D("0.10"))
            self.assertAlmostEqual(t["with_reserve"], t["delivered"] * D("1.1"), delta=D("0.01"))
            low, high = t["reserve_range"]
            self.assertLess(low, t["with_reserve"])
            self.assertLess(t["with_reserve"], high)

    def test_price_list_is_fresh(self):
        text = (cost.DATA / "costs.csv").read_text()
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(cost, "DATA", Path(tmp)):
            for name in ("scope.csv", "prices.csv", "rates.json"):
                (Path(tmp) / name).write_bytes((table.DATA / name).read_bytes())
            cost.save()
            self.assertEqual((Path(tmp) / "costs.csv").read_text(), text, "run python -m bodies.cost --csv")

    def test_a_new_hand_replaces_the_common_one(self):
        t = cost.total("outboard155")
        same = cost.total("outboard155", hand_usd=t["groups"]["hand"])
        self.assertAlmostEqual(same["goods"], t["goods"], delta=D("0.01"))


class Table(unittest.TestCase):
    def test_empty_until_the_comparison_ran(self):
        t = table.build()
        self.assertEqual((t["recommend"], t["why"]), (None, table.WAITING))
        self.assertTrue(all(r["success"] is None for r in t["rows"].values()))

    def test_it_says_what_the_numbers_leave_out(self):
        """The straight base, the licence duties, every body's list and the cost rules stand in what is printed and in the JSON."""
        t = table.build()
        with contextlib.redirect_stdout(io.StringIO()) as out:
            table.show(t)
        text = out.getvalue()
        self.assertIn("drives the base straight ahead only, in every plan on every body", text)
        self.assertIn("costs the five-axis arm of xlerobot most", text)
        self.assertEqual(t["base"], table.STRAIGHT)
        for body in bodies.ROBOTS:
            self.assertEqual(text.count(f"Simulation flatters {body}: "), len(t["rows"][body]["flatters"]))
            self.assertTrue(t["rows"][body]["flatters"])
        for part in ("1.8 times the .981 N m", "30 times a second", "astra_description: BSD in package.xml", "AstraArmController: none stated",
                     "duty: Changes have to be made available under the same licence", *cost.rates()["rules"]):
            self.assertIn(part, text)

    def test_rule(self):
        row = lambda rate, usd: dict(rate=rate, delivered_usd=usd, with_reserve=1.1 * usd)
        a, b = row(.90, 5400.), row(.85, 4500.)
        pick = lambda **rows: table.rule(rows, 5, 5000, present="a")[0]
        self.assertEqual(pick(a=a, b=b), "b")
        self.assertIsNone(pick(a=a, b=row(.84, 4500.)))
        self.assertIsNone(pick(a=a, b=row(.89, 4600.)))                 # 5,060 with the reserve
        self.assertEqual(pick(a=a, b=b, c=row(.86, 3000.)), "c")
        self.assertEqual(pick(a=a, b=row(.95, 4500.)), "b")             # the best one may be the cheaper one
        self.assertIsNone(pick(a=a, b=row(.95, 5000.), c=row(.89, 3000.)))      # 6 points behind the best
        self.assertIsNone(pick(a=row(.80, 3000.), b=row(.79, 4000.)))
        self.assertIsNone(pick(a=a, b=dict(b, rate=None)))

    def test_success_needs_the_same_requests_and_controller(self):
        lines = [run(b, k, delivered=k < 3) for b in bodies.ROBOTS for k in range(4)]
        t = table.build(list(table.runs(lines)))
        self.assertEqual(t["rows"]["xlerobot"]["success"]["with_touch"], [3, 4])
        self.assertEqual(t["rows"]["xlerobot"]["success"]["familiar"], [2, 2])
        self.assertEqual(t["recommend"], "xlerobot")            # made-up equal success: the cheapest under the ceiling
        with self.assertRaises(ValueError):
            table.build(list(table.runs(lines[:-1])))
        with self.assertRaises(ValueError):
            table.build(list(table.runs(lines[:-1] + [run("xlerobot", 3, False, controller="camera")])))
        with self.assertRaises(ValueError):
            table.build(list(table.runs(lines + lines[:1])))

    def test_all_bodies_are_judged_by_one_rule_for_hard_hits(self):
        """The same two runs on two bodies, one of which hit a panel with 621 N for 2.5 ms. When one body has no list of hits, neither body pays for it."""
        def rows(body, listed):
            hit = dict(kind="room", part="aupper", thing="side_return", phase="Reach", start=4.9, end=4.91, pressed_ms=2.5, looks=1, peak_N=621., Ns=1.2, counted=False)
            made = [judged(**dict(hits=[hit] * n) if listed else {}) for n in (1, 0)]
            return [dict(r, body=body, request=dict(r["request"], index=k)) for k, r in enumerate(made)]
        for listed, touch, words in ((True, [1, 2], "count on every side: they took 2 of 4 executed runs"), (False, [2, 2], "HARD HITS NOT COUNTED: 2 of 4 executed runs")):
            t = table.build(rows("outboard155", True) + rows("aharobot", listed))
            for body in ("outboard155", "aharobot"):
                self.assertEqual([t["rows"][body]["success"][k] for k in ("with_touch", "delivered", "strict")], [touch, [2, 2], [2, 2]])
            self.assertIn(words, t["hits"])
            with contextlib.redirect_stdout(io.StringIO()) as out:
                table.show(t)
            self.assertIn(t["hits"], out.getvalue())


class Decision(unittest.TestCase):
    """The owner's table: its words must quote the numbers that the command works out."""

    def setUp(self):
        self.t = {c: decision.build(c) for c in ("none", "firstbuild")}

    def test_every_body_ran_the_same_150_requests(self):
        doc, lists = json.loads((model.DATA / "decision.json").read_text()), decision.compared()
        self.assertEqual(set(doc["lists"]), set(bodies.ROBOTS))
        used = decision.lists_of(doc, lists)
        for name in (*(used[b] for b in bodies.ROBOTS), *doc["later"].values()):
            self.assertEqual({k: (r["task"], r["familiar"]) for k, r in lists[name].items()}, {k: (r["task"], r["familiar"]) for k, r in lists["base02"].items()})
            self.assertEqual(len(lists[name]), 150)
        for body in bodies.ROBOTS:
            self.assertEqual({r["body"] for r in lists[used[body]].values()}, {body})

    def test_counts_and_gains_agree(self):
        ours = self.t["firstbuild"]["rows"]["outboard155"]["success"]["won"]
        self.assertEqual(ours, 72)                              # base02, STATUS.md
        for body, r in self.t["firstbuild"]["rows"].items():
            if r["paired"]:
                self.assertEqual(r["success"]["won"] - ours, r["paired"]["gains"] - r["paired"]["losses"])
                at = (r["success"]["won"] - ours) / 150
                for low, high in (r["paired"]["by_request"], r["paired"]["by_task"]):
                    self.assertTrue(low <= at <= high)

    def test_the_rule_names_no_body_and_the_words_say_so(self):
        for t in self.t.values():
            self.assertIsNone(t["rule"]["pick"])
        t = self.t["firstbuild"]
        self.assertLessEqual(len(t["recommendation"]), 5)
        self.assertTrue(all(text.count(". ") == 0 for text in t["recommendation"]))         # one sentence each
        said = " ".join(t["recommendation"])
        prices = [t["rows"][b]["reserve_new_hand"] for b in ("outboard155", "aharobot", "xlerobot")] + [t["versions"][-1]["reserve"]]
        for usd in prices:
            self.assertIn(f"{usd:,.0f}", said)
        self.assertIn(f"{t['rows']['outboard155_flat']['success']['won']} against {t['rows']['outboard155']['success']['won']} of 150", said)

    def test_versions_take_real_lines_and_only_one_arm_is_under(self):
        self.assertEqual([v["under"] for v in self.t["none"]["versions"]], [False] * 4 + [True])
        ids = {r["id"] for r in cost.lines("outboard155")}
        for v in json.loads((model.DATA / "decision.json").read_text())["versions"]:
            self.assertLessEqual(set(v["change"]), ids)
            for key, z in v["change"].items():
                self.assertTrue("usd" not in z or z["link"] and z["checked"], key)
        self.assertEqual(cost.total("outboard155", 1., None, {}), cost.total("outboard155", 1.))
        z = self.t["firstbuild"]["versions"][-1]["at_most"]
        self.assertGreater(100 * (z["steps"][1] - z["steps"][0]) / z["steps"][2], 5)        # with the better controller one arm is far behind

    def test_the_licence_stands_in_the_table(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            decision.show(self.t["firstbuild"])
        for text in ("prohibits ANY commercial use", "Apache-2.0", "Simulated only", "Don't buy yet", "by task"):
            self.assertIn(text, out.getvalue())


if __name__ == "__main__":
    unittest.main()
