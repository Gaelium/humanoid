"""Cost scope and decision table: arithmetic on tracked data files, no simulation."""
import contextlib
import csv
import hashlib
import io
import json
import re
import tempfile
import unittest
from decimal import Decimal as D
from pathlib import Path
from unittest import mock

import bodies
from bodies import ceiling, cost, decision, model, table, trial
from bodies.tests.test_bodies import compiled
from hardware.hand import price
from plant import candidate
from tests.test_score_verdict import run as judged


BEFORE = "80b4bc92f00e4bb0ae9ad69bb495438077bbf1de125614e5b48a08c930b9d351"        # means, smoke and options of round4 in data/decision.json at f38dc97, before gather had read a result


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

    def test_the_robot_as_drawn_pays_nothing_twice_and_leaves_nothing_out(self):
        """Every row of hardware/hand/parts.csv is either in the sum of the drawn robot or named in data/rates.json with the line that already pays for it."""
        z, rows = cost.rates()["drawn"], price.rows()
        for body in bodies.ROBOTS:
            now, old = {r["id"]: r for r in cost.lines(body, drawn=True)}, {r["id"]: r for r in cost.lines(body)}
            self.assertEqual(len(now), len(cost.lines(body, drawn=True)))
            for r in rows:
                usd = D(r["buy_pair"]) * D(r["unit_usd"])
                out = r["group"] == "test" or r["group"] == "yoke" and body not in z["yoke_on"]
                with self.subTest(body=body, row=r["id"]):
                    if usd and not out and r["id"] not in z["not_taken"]:
                        self.assertEqual((now[r["id"]]["usd"], now[r["id"]]["china"], now[r["id"]]["confirmed"]), (usd, r["china"] == "1", r["class"] == "listing"))
                    elif r["id"] in now:                        # the bill's own line of that name, not this row
                        self.assertNotEqual(now[r["id"]]["why"], "hardware/hand/parts.csv")
            for key, line in z["not_taken"].items():
                self.assertIn(line.removeprefix("line "), now, key)
            names = {(k, r["item"]) for k, r in now.items()}                         # pins, bearing and bridge are in both lists, for other parts
            self.assertEqual({k for k, r in old.items() if (k, r["item"]) not in names}, {r["id"] for r in old.values() if r["group"] == "hand" and r["id"] != "wrist_extra"} | set(z["drops"]) & set(old))
            self.assertEqual(now["wrist"]["qty"], old["wrist"]["qty"])              # the servos of the drawn wrist are those of the arm
            self.assertEqual({r["id"] for r in now.values() if r["group"] == "sensor"}, {r["id"] for r in rows if r["group"] in ("cell", "unit") and r["class"] != "included"})
            self.assertEqual((now["cell"]["qty"], now["bridge"]["qty"]), (2, 2))    # one of each for each hand: the converter's address is fixed
            shops = {cost.shop(r["link"]) for r in now.values() if r["why"] != "hardware/hand/parts.csv"}
            self.assertFalse(shops & set(now["drawn_freight"]["note"].split(", ")))
        same = [sum(r["usd"] for r in cost.lines(b, drawn=True) if r["group"] in ("hand", "sensor", "wrist") and r["id"] != "wrist_extra") for b in bodies.ROBOTS[:3]]
        self.assertEqual(len(set(same)), 1)                                         # one hand, one sensor, one wrist for all that can carry them

    def test_what_was_quoted_and_the_way_from_there(self):
        """The sums of STATUS.md until 28 December 2026 can still be made, and the steps lead from them to today's."""
        old = cost.rates()["drawn"]["until"]["hand_usd"]
        for body, usd in zip(bodies.ROBOTS, ("5638.24", "5647.74", "5244.32", "3207.91")):
            way = cost.steps(body)
            self.assertEqual((cost.total(body, old)["with_reserve"], way[0][2]), (D(usd), D(usd)))
            self.assertEqual(way[-1][2], cost.total(body, drawn=True)["with_reserve"])
            self.assertEqual(sum(more for _, more, _ in way[1:]), way[-1][2] - way[0][2])

    def test_a_guess_lies_between_its_two_ends(self):
        ranges = cost.rates()["drawn"]["ranges"]
        self.assertLessEqual(set(ranges), {r["id"] for r in price.rows()})
        for body in bodies.ROBOTS:
            for r in cost.lines(body, drawn=True):
                low, high = cost.within(r)
                with self.subTest(body=body, line=r["id"]):
                    self.assertTrue(0 < low <= r["unit_usd"] <= high)
                    self.assertEqual(low == high, r["confirmed"] or low == high == r["unit_usd"])
            low, high = cost.span(body)
            t = cost.total(body, drawn=True)
            self.assertTrue(low < t["reserve_range"][0] and t["reserve_range"][1] < high)
            self.assertEqual(t["guessed_usd"], sum(r["usd"] for r in cost.lines(body, drawn=True) if r["basis"] in ("carried", "estimate")))
        for low, high, source in ranges.values():
            self.assertTrue(low < high and source)

    def test_the_servo_keeps_its_own_price_in_the_low_and_the_high_sum(self):
        """The low sum takes the cheapest known servo at exactly its price and the high sum the dearest. Both are worked out here a second time, with the servos added by hand."""
        keys, asked = cost.rates()["servo_lines"], [s["price"] for s in cost.servos()]
        cheap, dear = (f(p["usd"] for p in asked) for f in (min, max))
        for body in bodies.ROBOTS:
            for p in asked:
                rows = [r for r in cost.lines(body, change=cost.servo_at(body, p), drawn=True) if r["id"] in keys]
                self.assertEqual([r["id"] for r in rows], keys)
                self.assertEqual({cost.within(r) for r in rows}, {(p["usd"], p["usd"])}, body)
            n, none = sum(r["qty"] for r in rows), {k: dict(qty=0) for k in keys}
            for end, guess, usd, duty in zip(cost.span(body), ("low", "high"), (cheap, dear), ("duty_low", "duty_high")):
                rest = cost.total(body, duty=duty, change=none, drawn=True, guess=guess)["with_reserve"]
                self.assertAlmostEqual(end, rest + n * usd * (1 + D(".08") + cost.rates()[duty]) * D("1.1"), delta=D(".02"), msg=f"{body} {guess}")

    def test_every_line_is_classed(self):
        for body, drawn in ((b, d) for b in bodies.ROBOTS for d in (False, True)):
            for r in cost.lines(body, drawn=drawn):
                with self.subTest(body=body, line=r["id"], drawn=drawn):
                    self.assertIn(r["basis"], ("listing", "maker_bill", "carried", "estimate", *["search"] * drawn))
                    self.assertRegex(r["checked"], r"^20\d\d-\d\d-\d\d")
                    self.assertEqual(r["confirmed"], r["basis"] == "listing")
                    if r["basis"] in ("listing", "maker_bill"):
                        self.assertTrue(r["link"].startswith("https://") and r["checked"])
            t = cost.total(body, drawn=drawn)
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
        self.assertIn("Costs of the robots as drawn", text)
        self.assertEqual({b: t["rows"][b]["with_reserve"] for b in bodies.ROBOTS}, {b: float(cost.total(b, drawn=True)["with_reserve"]) for b in bodies.ROBOTS})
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
        for name in (*(used[b] for b in bodies.ROBOTS), *doc["later"].values(), doc["round4"]["base"], *doc["round4"]["lists"].values()):
            self.assertEqual({k: (r["task"], r["familiar"]) for k, r in lists[name].items()}, {k: (r["task"], r["familiar"]) for k, r in lists["base02"].items()})
            self.assertEqual(len(lists[name]), 150)
        for body in bodies.ROBOTS:
            self.assertEqual({r["body"] for r in lists[used[body]].values()}, {body})
        for body, name in doc["round4"]["lists"].items():
            self.assertEqual({r["body"] for r in lists[name].values()}, {body})

    def test_counts_and_gains_agree(self):
        ours = self.t["firstbuild"]["rows"]["outboard155"]["success"]["won"]
        self.assertEqual(ours, 72)                              # base02, STATUS.md
        for body, r in self.t["firstbuild"]["rows"].items():
            if r["paired"]:
                self.assertEqual(r["success"]["won"] - ours, r["paired"]["gains"] - r["paired"]["losses"])
                at = (r["success"]["won"] - ours) / 150
                for low, high in (r["paired"]["by_request"], r["paired"]["by_task"]):
                    self.assertTrue(low <= at <= high)

    def test_no_price_of_the_servo_turns_the_rule_and_the_words_say_so(self):
        """As drawn no body qualifies, in every condition and at every known price of the servo, and AhaRobot not even with servos for nothing. One price holds for all bodies."""
        for t in (*self.t.values(), decision.build("tuned"), decision.build("mid")):
            for b in ("outboard155", "outboard155_flat", "aharobot"):
                self.assertIsNone(t["rows"][b]["switch"])
                self.assertGreater(t["rows"][b]["without_servos"], 5000)
            self.assertEqual({z["pick"] for z in t["servo"]}, {None})
        t, rows = self.t["firstbuild"], self.t["firstbuild"]["rows"]
        for b in bodies.ROBOTS:
            less = 1.1 * 1.499 * (20.63 - 14.) * (2 + (28 if b == "aharobot" else 12))      # reserve, tax and duty on every servo of arms and jaws
            self.assertAlmostEqual(rows[b]["reserve_drawn"] - rows[b]["reserve_cheap_servo"], less, delta=.02)
            self.assertEqual(rows[b]["reserve_drawn"], float(cost.total(b, drawn=True)["with_reserve"]))
        said, made = " ".join(t["recommendation"]), {b: {v["name"]: v for v in t["versions"][b]} for b in t["versions"]}
        ours, theirs = made["outboard155"], made["aharobot"]
        for usd in (*(rows[b]["reserve_drawn"] for b in ("outboard155", "aharobot", "xlerobot")), rows["aharobot"]["reserve_cheap_servo"], ours["one lift and every cheaper source"]["reserve_cheap_servo"],
                    ours["one arm, 8 kg ballast"]["reserve"], theirs["one arm, 8 kg ballast"]["reserve"], t["own_wrist"][0], rows["outboard155"]["low"], rows["outboard155"]["high"]):
            self.assertIn(f"{usd:,.0f}", said)
        self.assertIn(f"{rows['outboard155']['guessed']:.0%} of our sum is guessed", said)
        self.assertEqual([b for b in made for v in made[b].values() if v["under"]], ["aharobot"])      # with one arm, and that is said
        for b in ("outboard155_flat", "aharobot"):
            for z in (rows, t["round4"]["rows"]):
                self.assertIn(f"{z[b]['success']['won']} against {z['outboard155']['success']['won']} of 150", said)
        self.assertIn(f"{rows['outboard155_flat']['reserve_drawn'] - rows['outboard155']['reserve_drawn']:.0f} dollars more", said)          # with the reserve, as every price there
        for word in ("licence forbids any commercial use", "no plan to sell", "buy nothing yet", "the wrist is not released"):
            self.assertIn(word, said)
        text = " ".join(t["not_yet"])
        self.assertIn(f"{rows['aharobot']['duty_range'][0]:,.0f}", text)
        self.assertIn(f"{rows['aharobot']['duty_range'][1]:,.0f}, or to {rows['aharobot']['duty_range_cheap_servo'][1]:,.0f}", text)
        wrists = sum(r["usd"] for r in cost.lines("outboard155", drawn=True) if r["group"] in ("sensor", "wrist") or r["id"] == "wrist")
        self.assertIn(f"about {wrists:,.0f} dollars before tax", text)

    def test_the_section_on_the_new_controller_quotes_the_sums(self):
        """No price of the servo, one lift, the makers' own wrist: every number in it is the one that the command works out."""
        doc, t = json.loads((model.DATA / "decision.json").read_text()), self.t["firstbuild"]
        said, dear = t["turn"][1], cost.servos()[0]["price"]
        for s in t["round4"]["servo"]:
            if s["usd"] in (20.63, 15.30, 14.):
                self.assertIn(f"{s['reserve']['aharobot']:,.0f}", said)
        lift = cost.total("aharobot", change=decision.change("aharobot", [doc["cuts"]["one lift"]], servo=dear), drawn=True)["with_reserve"]
        self.assertIn(f"With one lift for both arms it would land at {lift:,.0f}", said)
        self.assertIn(f"With servos for nothing it is {t['rows']['aharobot']['without_servos']:,.0f}", said)
        self.assertIn("lands at {:,.0f}, or {:,.0f} with the servo at 14".format(*t["own_wrist"]), said)
        arm = t["versions"]["aharobot"][-1]
        self.assertIn(f"AhaRobot with one arm lands at {arm['reserve']:,.0f} dollars. With the plain controller it is at most {100 * (73 - arm['at_most']['plain'][0]) / 150:.1f} points behind", t["turn"][2])
        for b, words in (("outboard155", "ours is at most {} of 150, {:.1f} points behind"), ("aharobot", "AhaRobot at most {}, {:.1f} points behind")):
            won, best, n = t["versions"][b][-1]["at_most"]["round4"]
            self.assertIn(words.format(won, 100 * (best - won) / n), t["turn"][2])
        pairs = lambda name, c="firstbuild": sum(r[c] for r in decision.compared()[name].values() if r["task"] in decision.PAIRS)
        self.assertIn(f"which delivers {pairs('base02')} of 40 requests for two arms", t["turn"][2])
        self.assertIn(f"it delivers {pairs('p3h-r4')} of those 40 on our own body and {pairs('p6-r4-aharobot')} on AhaRobot", t["turn"][2])
        self.assertIn("{outboard155} of 150 on our own body, {outboard155_flat} on the flat forearm and {aharobot} on AhaRobot".format(**{b: r["success"]["won"] for b, r in t["round4"]["rows"].items()}), t["turn"][0])
        self.assertIn("it was {outboard155}, {outboard155_flat} and {aharobot}".format(**{b: r["success"]["won"] for b, r in t["rows"].items()}), t["turn"][0])

    def test_the_brakes_and_the_number_of_lines_are_those_of_the_robot_as_drawn(self):
        t = self.t["none"]
        self.assertIn(f"About {t['rows']['outboard155']['unconfirmed'][1]} lines", t["rows"]["outboard155"]["effort"])
        for body, words in (("outboard155", "{:.0f} dollars of it, because the scope asks"), ("aharobot", "The brakes are {:.0f} dollars of it")):
            buys = {r["id"]: r["qty"] for r in cost.lines(body, drawn=True)}            # two brakes on the pitch joints, with their magnets, channels and cable
            gone = dict(pitch_brakes=dict(qty=0), brakeflex=dict(qty=0), magnets=dict(qty=buys["magnets"] - 2), switching=dict(qty=buys["switching"] - 2))
            less = cost.total(body, drawn=True)["with_reserve"] - cost.total(body, change=gone, drawn=True)["with_reserve"]
            self.assertIn(words.format(less), t["versions"][body][0]["open"])

    def test_where_the_drawn_wrist_could_be_cheaper(self):
        """The three dearest rows are the three that are named, with their sums."""
        rows, text = decision.unit_and_yoke("outboard155"), " ".join(self.t["none"]["cheaper_wrist"])
        first = sorted(rows, key=lambda r: -r["usd"])[:3]
        self.assertEqual([r["id"] for r in first], ["sheets_yoke", "sheets_unit", "small_yoke"])
        self.assertEqual({r["basis"] for r in first}, {"estimate"})
        self.assertIn(f"Three rows are {sum(r['usd'] for r in first):,.0f} of the {sum(r['usd'] for r in rows):,.0f} dollars", text)
        self.assertIn("{:.0f}, the cut pieces of the sensor units {:.0f}, screws, spacers and glue of the yoke {:.0f}".format(*(r["usd"] for r in first)), text)
        ball, = (r for r in rows if r["id"] == "bearing_3804")
        self.assertIn(f"would save {ball['qty'] * (ball['unit_usd'] - cost.within(ball)[0]):.0f} dollars", text)

    def test_the_price_of_one_arm_and_what_it_cannot_do(self):
        """Half of the arm links go with the arm: 2 of 4 stay."""
        doc = json.loads((model.DATA / "decision.json").read_text())
        for body, two in (("outboard155", 4), ("outboard155_flat", 2)):
            self.assertEqual({r["id"]: r["qty"] for r in cost.lines(body)}["links"], two)
            self.assertEqual(decision.change(body, [doc["cuts"]["one arm"]])["links"]["qty"], D(two) / 2)
        one = self.t["firstbuild"]["versions"]["outboard155"][-1]
        self.assertEqual((one["name"], one["reserve"], one["reserve_cheap_servo"]), ("one arm, 8 kg ballast", 5271.1, 5194.57))
        lost = [r for r in decision.compared()["base02"].values() if r["task"] in decision.PAIRS]
        said, = (x for x in self.t["firstbuild"]["recommendation"] if "with one arm it lands" in x)
        half = decision.one_hand("outboard155", doc["once"])
        self.assertEqual([float(half[k]["qty"]) for k in ("sheets_yoke", "sheets_first", "cell", "small_yoke") if k in half], [43, 1, 1])      # sheets_first isn't halved, packs stay whole
        for part in ("5,271", "5,195", "can't do bowl, plate, bin and handoff", f"{len(lost)} of the 150 requests"):
            self.assertIn(part, said)

    def test_the_lists_that_settled_it_are_named(self):
        text = self.t["firstbuild"]["turn"][3]
        for part in ("p6-r4-aharobot", "p6-r4-flat", "none, tuned, mid and firstbuild", "150 jobs each", "against p3h-r4"):
            self.assertIn(part, text)
        for c, t in self.t.items():
            self.assertIn(f"{t['round4']['needed']} {'of 150 without errors' if c == 'none' else 'as a first build'}", text)

    def test_why_xlerobot_is_out(self):
        """The argument that holds, and the counts that speak for the body beside it."""
        t, said = self.t["none"], " ".join(self.t["none"]["explained"])
        z = t["xlerobot"]["ceiling"]
        most = max(v["clear any"] for v in z.values())
        self.assertLess(most, t["xlerobot"]["needed"])
        self.assertIn(f"needs {t['xlerobot']['needed']} of 150 without errors. With the cart at one stop for picking and placing at most {most} ", said)
        self.assertIn(f"As a first build it needs {self.t['firstbuild']['xlerobot']['needed']}", said)
        self.assertIn("{} and {} are left at 1.8 N m".format(*(z[f"light/{p}"]["clear 1.8"] for p in ("planner", "free"))), said)
        self.assertIn("{} and {} at stall torque".format(*(z[f"common/{p}"]["clear 2.942"] for p in ("planner", "free"))), said)
        spoons = max(json.loads((model.DATA / "xlerobot_ceiling.json").read_text())[k]["tasks"]["place"]["spoon"] for k in z)
        moving = 107 + spoons                                   # 107: a separate reader's count, not made by a command here
        self.assertEqual(moving, 115)
        self.assertLess(moving, t["xlerobot"]["needed"])
        self.assertIn(f"the same share of {moving} is about {72 / 135 * moving:.0f}.", said)
        self.assertLess(72 / 135 * moving, self.t["firstbuild"]["xlerobot"]["needed"])
        self.assertNotIn("no setting saves it", said)
        short, = (x for x in t["recommendation"] if x.startswith("Not XLeRobot"))
        for text in (said, short, t["turn"][1], ceiling.__doc__):          # the bound of the count stands wherever it is quoted
            for part in ("one stop", str(most), "drive in between", f"about {moving}", "130"):
                self.assertIn(part, " ".join(text.lower().split()))
            self.assertNotIn("whatever the motors and the planner", text)

    def test_the_same_cuts_on_both_bodies(self):
        doc, t = json.loads((model.DATA / "decision.json").read_text()), self.t["firstbuild"]
        self.assertEqual([v["name"] for v in t["versions"]["aharobot"]], [v["name"] for v in t["versions"]["outboard155"]])
        for b, dear, cheap in (("outboard155", [0] * 6, [0] * 6), ("aharobot", [0, 0, 0, 0, 0, 1], [0, 0, 0, 0, 0, 1])):
            self.assertEqual([[int(v[k]) for v in t["versions"][b]] for k in ("under", "under_cheap_servo")], [dear, cheap])
        buys = {b: {r["id"]: r for r in cost.lines(b, drawn=True)} for b in t["versions"]}
        for name, cut in doc["cuts"].items():
            self.assertLessEqual(set(cut), {k for b in buys.values() for k in b}, name)     # no line that nobody buys
            for key, z in cut.items():
                self.assertTrue("usd" not in z or z["link"] and z["checked"], key)
        for v in doc["versions"]:
            for b in buys:
                changed = decision.change(b, [doc["cuts"][k] for k in v["cuts"]], v.get("keep", {}).get(b, ()))
                self.assertTrue(all(0 <= z["qty"] for z in changed.values()))
                self.assertTrue(all(changed[k]["qty"] < buys[b][k]["qty"] or "usd" in changed[k] or k == "mast" for k in changed))
        for b, words in (("outboard155", "three of the four new prices are estimates"), ("aharobot", "two of the three new prices are estimates")):
            new = [z["class"] for k, z in doc["cuts"]["cheaper sources"].items() if "usd" in z and k in buys[b]]
            self.assertEqual((new.count("estimate"), len(new)), dict(outboard155=(3, 4), aharobot=(2, 3))[b])
            self.assertIn(words, t["versions"][b][1]["open"])
        z = t["versions"]["outboard155"][-1]["at_most"]
        self.assertGreater(100 * (z["steps"][1] - z["steps"][0]) / z["steps"][2], 5)        # with the better controller one arm is far behind
        self.assertNotIn("steps", t["versions"]["aharobot"][-1]["at_most"])                 # never run there

    def test_what_was_written_before_the_result_stays_as_it_was(self):
        """Nobody edits these words now that the count is known. Each of them has its date."""
        z = json.loads((model.DATA / "decision.json").read_text())["round4"]
        self.assertEqual(hashlib.sha256(json.dumps([z["means"], z["smoke"], z["options"]], sort_keys=True).encode()).hexdigest(), BEFORE)
        self.assertEqual(set(z["written"]), {*z["means"], "smoke", "options"})
        self.assertTrue(all(re.match(r"2[68] December 2026", x) for x in z["written"].values()))
        self.assertEqual(z["result"]["date"], "29 December 2026")

    def test_what_the_result_says_is_what_was_counted(self):
        """The words written after the result, against data/compared.csv."""
        z, clear, lists = self.t["firstbuild"]["round4"], self.t["none"]["round4"], decision.compared()
        mid, said, rows = decision.build("mid")["round4"], z["result"]["says"], z["rows"]
        won = lambda z, b="aharobot": z["rows"][b]["success"]["won"]
        self.assertEqual((z["found"], clear["found"], mid["found"], z["waiting"]), ("not within", "within", "not within", []))
        self.assertEqual({s["pick"] for s in z["servo"]}, {None})
        low, high = (round(100 * x) for x in rows["aharobot"]["paired"]["by_request"])
        self.assertTrue(low < -5 < high)                                            # so it is called close, by the words fixed before
        self.assertIn(f"AhaRobot delivers {won(z)} of 150 as a first build and needed {z['needed']}; it is {100 * (won(z, 'outboard155') - won(z)) / 150:.1f} points behind ours", said[0])
        self.assertIn(f"{low} to {high} points", said[0])
        self.assertIn(f"({won(clear)} of 150, where {clear['needed']} were needed, because the flat forearm has {won(clear, 'outboard155_flat')} there and not only the {won(clear, 'outboard155')} of ours)", said[1])
        self.assertIn(f"({won(mid)} of 150, where {mid['needed']} were needed)", said[1])
        ours, theirs = lists["p3h-r4"], lists["p6-r4-aharobot"]
        lost = [k for k, r in theirs.items() if r["firstbuild"] < ours[k]["firstbuild"]]
        self.assertIn(f"AhaRobot lost {len(lost)} requests that ours delivered and won {rows['aharobot']['paired']['gains']} that ours lost", said[2])
        self.assertEqual(sorted(map(int, re.findall(r"\d+", said[2].split("Of the 13,")[1]))), sorted(lost))
        self.assertEqual({k for k in lost if theirs[k]["refusal"]}, {108, 140})

    def test_what_the_recount_says_starts_from_what_was_counted(self):
        """The trial runs of the separate agent are in no list. What they started from is in data/compared.csv, and the sums made with them have to add up."""
        z, lists = self.t["firstbuild"]["round4"], decision.compared()
        said, count = " ".join(z["result"]["says"]), {b: z["rows"][b]["success"]["won"] for b in ("aharobot", "outboard155")}
        ran = {b: [r for r in lists[n].values() if not r["refusal"]] for b, n in (("aharobot", "p6-r4-aharobot"), ("outboard155", "p3h-r4"))}
        dishes = {b: [r for r in rs if r["task"] in ("plate", "bowl")] for b, rs in ran.items()}
        had = {b: sum(r["firstbuild"] for r in rs) for b, rs in dishes.items()}
        self.assertIn(f"AhaRobot went from {had['aharobot']} to 16 of {len(dishes['aharobot'])} (won plates 18 and 123 and bowl 62, lost none), ours from {had['outboard155']} to 16 of {len(dishes['outboard155'])}", said)
        self.assertEqual({(r["task"], r["index"]) for r in dishes["aharobot"] if r["index"] in (18, 62, 123) and not r["firstbuild"]}, {("plate", 18), ("bowl", 62), ("plate", 123)})
        self.assertEqual(had["aharobot"] + 3, 16)
        self.assertIn(f"{count['aharobot'] + 3} against {count['outboard155'] + 16 - had['outboard155']} of 150, inside the line of {z['needed']}", said)
        self.assertIn(f"on its {sum(not r['firstbuild'] for r in ran['aharobot'])} misses that have a plan", said)
        self.assertIn("It is a hint and no result", said)
        self.assertIn("all 1,800 runs with the exact room, 600 from each of the three lists, get the verdict that is stored", said)
        self.assertEqual(sum(len(lists[n]) for n in z["lists"].values()) * 4, 1800)                    # 150 requests, four conditions each

    def test_the_words_of_the_first_screen(self):
        t = self.t["firstbuild"]
        f, z, rows = t["first"], t["round4"], t["rows"]
        said = " ".join([f["recommended"], f["because"], *f["others"], *f["change"], *f["not_shown"]])
        self.assertTrue(f["recommended"].startswith("our own body with two arms, outboard155. Buy nothing"))
        self.assertIn(f"from {rows['outboard155']['low']:,.0f} to {rows['outboard155']['high']:,.0f} dollars", f["because"])
        self.assertAlmostEqual(rows["outboard155"]["guessed"], 2 / 3, delta=.03)
        for part in rows["outboard155"]["left_out"].split(", ")[:6]:
            self.assertIn(part, f["because"])
        self.assertGreater(rows["outboard155"]["reserve_drawn"], t["ceiling"])                          # the ceiling is asked only of a body that would replace ours, and none passes the rule
        self.assertEqual({s["pick"] for s in z["servo"]}, {None})
        by = lambda b: "{} to {} points".format(*(round(100 * x) for x in z["rows"][b]["paired"]["by_request"]))
        for words in (f"needed {z['needed']} of 150", f"has {z['rows']['aharobot']['success']['won']}.", by("aharobot"), by("outboard155_flat"), f"{rows['aharobot']['reserve_drawn']:,.0f} dollars",
                      f"costs {rows['outboard155_flat']['reserve_drawn'] - rows['outboard155']['reserve_drawn']:.0f} dollars more", "drives of both wrists together for at most {1:.0f} dollars before tax, where they cost {0:,.0f} as drawn, with servos at 14 dollars".format(*t["wrist_may_cost"]["aharobot"][1]),
                      f"Ours is over {t['ceiling']:,} itself, at {rows['outboard155']['reserve_drawn']:,.0f} dollars", "with this search and the common hand it can't deliver more than 9",
                      f"where {self.t['none']['xlerobot']['needed']} are needed without errors"):
            self.assertIn(words, said)
        with open(model.DATA.parents[1] / "score/results/claim-r6.csv", newline="") as file:       # our body with the camera and with the exact room, once02 and once03 together
            r4 = [r for r in csv.DictReader(file) if r["side"] == "round4" and r["condition"] == "firstbuild"]
        seen, known = ([int(r["delivered_with_touch"]) for r in r4 if r["controller"] == c] for c in ("camera", "known"))
        self.assertEqual((len(seen), len(known)), (300, 300))
        self.assertIn(f"delivers {sum(seen)} where the exact room gives {sum(known)}, of 300 other requests", said)

    def test_a_person_finds_count_price_licence_and_recommendation_at_once(self):
        for c, t in self.t.items():
            with contextlib.redirect_stdout(io.StringIO()) as out:
                decision.show(t)
            lines = out.getvalue().splitlines()
            self.assertLessEqual(len(lines), 50)
            self.assertLessEqual(max(map(len, lines)), decision.WIDE)
            top = "\n".join(lines[:12])
            for words in ("simulated or calculated", "RECOMMENDED: our own body with two arms", "Buy nothing", "Why not now", "may be sold, licence", 'NO, its licence "prohibits ANY commercial use"', "Apache-2.0"):
                self.assertIn(words, top)
            for b, r in t["rows"].items():
                row, = (x for x in lines[:12] if x.split()[:1] == [b])
                self.assertIn(f"${r['reserve_drawn']:,.0f}", row)
                self.assertIn(f" {r['success']['won']} ", row)
                self.assertIn("not run" if b == "xlerobot" else f"{t['round4']['rows'][b]['success']['won']} (", row)
            self.assertEqual("rest on firstbuild, not on" in out.getvalue(), c != "firstbuild")

    def test_what_the_words_before_the_result_quote_adds_up(self):
        """The numbers in the words are those that the command works out."""
        for c, asks in (("firstbuild", "AhaRobot needs 130"), ("none", "No errors (134 needed)")):
            z = self.t[c]["round4"]
            self.assertEqual(z["lists"], dict(outboard155="p3h-r4", aharobot="p6-r4-aharobot", outboard155_flat="p6-r4-flat"))
            ours = z["rows"]["outboard155"]["success"]["won"]
            self.assertEqual(ours, dict(firstbuild=137, none=141)[c])
            self.assertIn(asks, z["means"]["what counts"])
            self.assertIn(str(decision.needed(ours, 150, 5)), asks)         # by our own count alone. Without errors the flat forearm has one more, so 135 were needed in the end
        said, rows = z["means"]["price"], self.t["none"]["rows"]
        for usd in (z["servo"][0]["reserve"]["outboard155"], z["servo"][0]["reserve"]["outboard155_flat"], z["servo"][0]["reserve"]["aharobot"], z["servo"][-1]["reserve"]["aharobot"], rows["aharobot"]["without_servos"]):
            self.assertIn(f"{usd:,.0f}", said)
        self.assertIsNone(z["switch"])
        self.assertGreater(min(s["reserve"][b] for s in z["servo"] for b in s["reserve"]), 5000)
        (goods, dear), (_, cheap) = self.t["none"]["wrist_may_cost"]["aharobot"]
        self.assertLess(dear, 0)
        self.assertIn(f"cost {goods:,.0f} dollars before tax as drawn. With the servo at 14 dollars they may cost {cheap:.0f}, and at 20.63 it stays over 5,000 even without them", z["means"]["within"])
        low = [float(cost.total("aharobot", change=cost.servo_at("aharobot", s["price"]), drawn=True, guess="low")["with_reserve"]) for s in (cost.servos()[0], cost.servos()[-1])]
        self.assertIn("lands at {:,.0f} dollars with the servo at 20.63, still over, and at {:,.0f} with the servo at 14".format(*low), z["means"]["if the guesses are too high"])
        self.assertIn(f"{rows['aharobot']['guessed']:.0%} of the sum of AhaRobot is guessed", z["means"]["if the guesses are too high"])
        tuned = decision.build("tuned")["round4"]                               # p3h-r4 didn't ask for it, so the two others stand there without a comparison
        self.assertEqual((set(tuned["rows"]), [r["paired"] for r in tuned["rows"].values()], tuned["found"], "needed" in tuned), ({"aharobot", "outboard155_flat"}, [None, None], None, False))
        said = " ".join(o["option"] for o in z["options"])
        for name in (*trial.SWITCHES, *candidate.OPTIONS):
            self.assertIn(name, said)

    def test_the_answer_when_the_lists_are_in(self):
        doc, lists = json.loads((model.DATA / "decision.json").read_text()), decision.compared()
        ours = lists["p3h-r4"]
        lists = {k: v for k, v in lists.items() if not k.startswith("p6-r4")}

        def like(n):
            """Ours with n of its deliveries lost, or that many failures delivered."""
            change = [k for k, r in ours.items() if r["firstbuild"] == (n > 0)][:abs(n)]
            return {k: dict(r, firstbuild=1 - r["firstbuild"] if k in change else r["firstbuild"]) for k, r in ours.items()}
        z = decision.round4(doc, dict(lists, **{"p6-r4-aharobot": like(5)}), "firstbuild")
        self.assertEqual((z["found"], z["waiting"], z["rows"]["aharobot"]["paired"]["losses"], {s["pick"] for s in z["servo"]}), (None, ["p6-r4-flat"], 5, {None}))
        for lost, more, found in ((7, 0, "within"), (8, 0, "not within"), (7, 1, "not within"), (-1, 0, "within")):
            z = decision.round4(doc, dict(lists, **{"p6-r4-aharobot": like(lost), "p6-r4-flat": like(-more)}), "firstbuild")
            self.assertEqual((z["found"], z["waiting"]), (found, []))
            self.assertEqual({s["pick"] for s in z["servo"]}, {None})             # whatever it scores, the price keeps it out
            with contextlib.redirect_stdout(io.StringIO()) as out:
                decision.show_round4(z, "firstbuild")
            self.assertEqual([line.split(" (")[0].strip() for line in out.getvalue().splitlines() if "=>" in line], [f"=> {found}"])

    def test_gather_takes_a_list_when_it_is_done(self):
        def runs(body, **other):
            return [dict(r := judged(), body=body, request=dict(r["request"], index=k, salt="s", seed=k), **other) for k in range(2)]
        doc = dict(round4=dict(base="ours", lists=dict(aharobot="aha", outboard155_flat="flat")))
        have = dict(ours=runs("outboard155"), aha=runs("aharobot"), flat=runs("outboard155_flat"))
        found, _, waiting = decision.round4_lists(doc, have.get, lambda n: n == "aha")
        self.assertEqual((list(found), waiting), (["ours", "aha"], ["flat"]))
        found, _, waiting = decision.round4_lists(doc, have.get, lambda n: False)
        self.assertEqual((list(found), waiting, len(found["ours"])), (["ours"], ["aha", "flat"], 2))
        have["aha"] = runs("aharobot", options=dict(feel=True))
        with self.assertRaisesRegex(ValueError, "other options"):
            decision.round4_lists(doc, have.get, lambda n: True)

    def test_the_licence_stands_in_the_table(self):
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            decision.show_all(self.t["firstbuild"])
        said = " ".join(out.getvalue().split())
        for text in ("This project explicitly prohibits ANY commercial use", bodies.model.SPEC["aharobot"]["licence_link"], "Apache-2.0", "Simulated only", "DON'T BUY YET", "by task", "servo 14.00", "even with servos for nothing: outboard155",
                     "They belong to a robot with simpler hands"):
            self.assertIn(text, said)
        for text in ("is not finished", "waiting for", "has now been sent", "until the list", "no separate agent", "no count of it can be above"):     # every list of the comparison is in, and counted again
            self.assertNotIn(text, said)


if __name__ == "__main__":
    unittest.main()
