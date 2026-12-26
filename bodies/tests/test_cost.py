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
        self.assertEqual(len(rates["rules"]), 6)
        self.assertEqual({r["unit_usd"] for b in bodies.ROBOTS for r in cost.lines(b) if r["id"] in rates["servo_lines"]}, {D("20.63")})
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

    def test_the_low_duty_is_for_the_servos_alone(self):
        """The exclusion names small motors: slides, hub motors, drivers, profiles and magnets keep the rate in force. The high end is for every line."""
        for body in bodies.ROBOTS:
            china = {r["id"]: r["usd"] for r in cost.lines(body) if r["china"]}
            servos = sum(china[k] for k in ("wrist", "wrist_extra"))
            self.assertGreater(len(china), 2)
            paid = {k: cost.total(body, duty=k)["duty"] for k in ("duty_low", "duty_china", "duty_high")}
            self.assertEqual(paid["duty_low"], cost.cents(servos * D(".169") + (sum(china.values()) - servos) * D(".419")))
            self.assertEqual(paid["duty_china"], cost.cents(sum(china.values()) * D(".419")))
            self.assertEqual(paid["duty_high"], cost.cents(sum(china.values()) * D(".494")))
            self.assertEqual(cost.total(body)["reserve_range"], [cost.total(body, duty=k)["with_reserve"] for k in ("duty_low", "duty_high")])
        self.assertEqual(cost.total("aharobot", 272.72)["reserve_range"][0], D("5085.47"))        # as the separate check has it

    def test_servo_prices(self):
        """The first one is that of the sums and the only confirmed one; dearest first, each with a source and a date."""
        asked, new = cost.servos(), {r["id"]: r for r in cost.read("prices.csv")}
        usd = [z["price"]["usd"] for z in asked]
        self.assertEqual(usd, sorted(usd, reverse=True))
        self.assertEqual([z["confirmed"] for z in asked], [True] + [False] * (len(asked) - 1))
        for key in cost.rates()["servo_lines"]:
            self.assertEqual(D(new[key]["unit_usd"]), usd[0])
        for z in asked:
            self.assertRegex(z["price"]["checked"], r"^2026-12-\d\d$")
            self.assertTrue(z["price"]["link"].startswith("https://"))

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

    def test_the_servo_price_turns_the_rule_and_the_words_say_so(self):
        """No body qualifies at the confirmed price, AhaRobot does at the cheapest, in every condition. One price holds for all bodies."""
        for t in (*self.t.values(), decision.build("tuned"), decision.build("mid")):
            turn = t["rows"]["aharobot"]["switch"]
            self.assertAlmostEqual(turn, 15.34, delta=.005)
            self.assertEqual([z["pick"] for z in t["servo"]], [None if z["usd"] > turn else "aharobot" for z in t["servo"]])
            self.assertIn("never sold", t["servo"][-1]["why"])
        t, rows = self.t["firstbuild"], self.t["firstbuild"]["rows"]
        for b in bodies.ROBOTS:
            less = 1.1 * 1.499 * (20.63 - 14.) * (28 if b == "aharobot" else 12)            # reserve, tax and duty on every servo of the arms
            self.assertAlmostEqual(rows[b]["reserve_new_hand"] - rows[b]["reserve_cheap_servo"], less, delta=.02)
        exact = cost.total("aharobot", 272.72, change=decision.change("aharobot", [], servo=dict(cost.servos()[0]["price"], usd=turn)))
        self.assertAlmostEqual(float(exact["with_reserve"]), 5000., delta=.02)
        self.assertLessEqual(len(t["recommendation"]), 5)
        self.assertTrue(all(text.count(". ") == 0 for text in t["recommendation"]))         # one sentence each
        said, made = " ".join(t["recommendation"]), {b: {v["name"]: v for v in t["versions"][b]} for b in t["versions"]}
        ours, theirs = made["outboard155"], made["aharobot"]
        for usd in (*(rows[b]["reserve_new_hand"] for b in ("outboard155", "aharobot", "xlerobot")), rows["aharobot"]["reserve_cheap_servo"],
                    ours["one lift and every cheaper source"]["reserve_cheap_servo"], ours["one arm, 8 kg ballast"]["reserve"]):
            self.assertIn(f"{usd:,.0f}", said)
        for price in (turn, theirs["every cheaper source of 16 December"]["switch"]):
            self.assertIn(f"{price:.2f}", said)
        for b, other in (("outboard155_flat", "outboard155"), ("aharobot", "outboard155")):
            self.assertIn(f"{rows[b]['success']['won']} against {rows[other]['success']['won']} of 150", said)
        self.assertIn(f"{rows['outboard155_flat']['reserve_new_hand'] - rows['outboard155']['reserve_new_hand']:.0f} dollars more", said)          # with the reserve, as every price there
        for word in ("licence forbids any commercial use", "no plan to sell", "buy nothing for either body yet"):
            self.assertIn(word, said)
        self.assertIn(f"{theirs['one lift for both arms']['reserve']:,.0f} even", t["turn"][1])
        text = " ".join(t["not_yet"])
        self.assertIn(f"{rows['aharobot']['duty_range'][0]:,.0f}", text)
        self.assertIn(f"{rows['aharobot']['duty_range_cheap_servo'][1]:,.0f}", text)

    def test_the_list_that_would_settle_it_is_named(self):
        text = self.t["firstbuild"]["turn"][3]
        for part in ("options of steps04", "on aharobot", "none and firstbuild", "150 jobs"):
            self.assertIn(part, text)
        for c, t in self.t.items():
            self.assertIn(f"{decision.needed(t['new_controller']['steps']['won'], 150, 5)} {'of 150 without errors' if c == 'none' else 'as a first build'}", text)

    def test_why_xlerobot_is_out(self):
        """The argument that holds, and the counts that speak for the body beside it."""
        t, said = self.t["none"], " ".join(self.t["none"]["explained"])
        z = t["xlerobot"]["ceiling"]
        most = max(v["clear any"] for v in z.values())
        self.assertLess(most, t["xlerobot"]["needed"])
        self.assertIn(f"needs {t['xlerobot']['needed']} of 150 without errors, and at most {most} ", said)
        self.assertIn(f"As a first build it needs {self.t['firstbuild']['xlerobot']['needed']}", said)
        self.assertIn("{} and {} are left at 1.8 N m".format(*(z[f"light/{p}"]["clear 1.8"] for p in ("planner", "free"))), said)
        self.assertIn("{} and {} at stall torque".format(*(z[f"common/{p}"]["clear 2.942"] for p in ("planner", "free"))), said)
        self.assertIn(f"about {72 / 135 * most:.0f}", said)
        self.assertNotIn("no setting saves it", said)

    def test_the_same_cuts_on_both_bodies(self):
        doc, t = json.loads((model.DATA / "decision.json").read_text()), self.t["firstbuild"]
        self.assertEqual([v["name"] for v in t["versions"]["aharobot"]], [v["name"] for v in t["versions"]["outboard155"]])
        for b, dear, cheap in (("outboard155", [0, 0, 0, 0, 0, 1], [0, 0, 0, 0, 1, 1]), ("aharobot", [0, 0, 1, 1, 1, 1], [1] * 6)):
            self.assertEqual([[int(v[k]) for v in t["versions"][b]] for k in ("under", "under_cheap_servo")], [dear, cheap])
        buys = {b: {r["id"]: r for r in cost.lines(b)} for b in t["versions"]}
        for name, cut in doc["cuts"].items():
            self.assertLessEqual(set(cut), {k for b in buys.values() for k in b}, name)     # no line that nobody buys
            for key, z in cut.items():
                self.assertTrue("usd" not in z or z["link"] and z["checked"], key)
        for v in doc["versions"]:
            for b in buys:
                changed = decision.change(b, [doc["cuts"][k] for k in v["cuts"]], v.get("keep", {}).get(b, ()))
                self.assertTrue(all(0 <= z["qty"] for z in changed.values()))
                self.assertTrue(all(changed[k]["qty"] < buys[b][k]["qty"] or "usd" in changed[k] or k == "mast" for k in changed))
        for b, words in (("outboard155", "four of the five new prices are estimates"), ("aharobot", "three of the four new prices are estimates")):
            new = [z["class"] for k, z in doc["cuts"]["cheaper sources"].items() if "usd" in z and k in buys[b]]
            self.assertEqual((new.count("estimate"), len(new)), dict(outboard155=(4, 5), aharobot=(3, 4))[b])
            self.assertIn(words, t["versions"][b][1]["open"])
        z = t["versions"]["outboard155"][-1]["at_most"]
        self.assertGreater(100 * (z["steps"][1] - z["steps"][0]) / z["steps"][2], 5)        # with the better controller one arm is far behind
        self.assertNotIn("steps", t["versions"]["aharobot"][-1]["at_most"])                 # never run there

    def test_the_licence_stands_in_the_table(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            decision.show(self.t["firstbuild"])
        for text in ("prohibits ANY commercial use", "Apache-2.0", "Simulated only", "Don't buy yet", "by task", "servo 14.00", "falls under the ceiling below 15.34 dollars"):
            self.assertIn(text, out.getvalue())


if __name__ == "__main__":
    unittest.main()
