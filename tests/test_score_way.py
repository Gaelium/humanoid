"""Carried or pushed: score/way.py and the rules of 24 December 2026 on made-up ways. The runs with physics are the tricks (python -m score.tricks)."""
import base64
import contextlib
import io
import itertools
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zlib

import numpy as np

from fable import skills_furniture
from score import compare, press, regress, sets, table, verdict, way, why
from simq import store
from tests.test_score_verdict import run as made

HOLD, FREE, REST = 1 | 2 | 64, 0, way.REST
STILL = dict(way.NOTHING)


def rows(*parts, start=(.0, .0, .0)):
    """parts: (ticks, x, y, z in mm at their end, degrees, bits[, robot part]). Every part goes there in a straight line."""
    out, at = [(0., *start, 0., 1., REST, -1)], np.array([*start, 0.])
    for n, x, y, z, deg, bits, *part in parts:
        to = np.array([x, y, z, deg])
        for i in range(n):
            here = at + (to - at) * (i + 1) / n
            out.append((len(out) * .005, *here[:3] / 1e3, np.radians(here[3]), 1., bits, part[0] if part else -1))
        at = to
    return np.array(out)


def run(events=(), **more):
    """A record that knows its press as soon as it knows its way."""
    return made(events, **(dict(press=dict(press.NOTHING)) if "way" in more else {}), **more) if "press" not in more else made(events, **more)


def judged(r, kind="loose", headed=True):
    return way.judge(r, kind, headed, lambda i: f"phase of {i}", lambda g: f"geom{int(g)}")


UP, OVER, DOWN = (50, 0, 0, 60, 0, HOLD), (100, 150, 0, 60, 0, HOLD), (50, 150, 0, 0, 0, HOLD)


class Ways(unittest.TestCase):
    def fine(self, z):
        return not verdict.pushed(dict(executed=True, metrics=dict(way=z, press=press.NOTHING)))

    def test_carried(self):
        z = judged(rows(UP, OVER, DOWN, (20, 150, 0, 0, 0, REST)))
        self.assertTrue(self.fine(z))
        self.assertEqual((z["pushed_mm"], z["turned_deg"], z["dragged_mm"], z["slid_mm"], z["push"]), (0., 0., 0., 0., None))
        self.assertAlmostEqual(z["from_s"], .005 * (200 - 2), delta=.011)       # 3 mm above its end

    def test_carried_low(self):
        """9 mm above a shelf is a carry. 2 mm is none, and neither is 9 mm with something under it."""
        for high, bits, fine in ((9, HOLD, True), (4, HOLD, True), (2, HOLD, False), (0, HOLD | REST, False), (9, HOLD | REST, False)):
            z = judged(rows((20, 0, 0, high, 0, HOLD), (100, 150, 0, high, 0, bits), (20, 150, 0, 0, 0, bits), (20, 150, 0, 0, 0, REST)))
            self.assertEqual(self.fine(z), fine, (high, bits, z))

    def test_pushed_after_it_was_set_down(self):
        """By a hand that holds it, by a finger, by nobody: the way counts, and the record says what was on it."""
        for bits, part, held in ((HOLD | REST, 7, True), (REST | 1, 7, False), (REST | way.OTHER, 9, False), (REST, -1, False)):
            z = judged(rows(UP, OVER, DOWN, (20, 150, 0, 0, 0, REST), (40, 150, 35, 0, 0, bits, part), (20, 150, 35, 0, 0, REST)))
            self.assertAlmostEqual(z["pushed_mm"], 35., delta=.1)
            self.assertFalse(self.fine(z))
            self.assertEqual((z["push"]["part"], z["push"]["held"]), (None if part < 0 else f"geom{part}", held))
            self.assertAlmostEqual(z["push"]["t"], .005 * (221 + 12), delta=.02)
        there_and_back = judged(rows(UP, OVER, DOWN, (20, 150, 30, 0, 0, REST | 1), (20, 150, 0, 0, 0, REST | 1)))
        self.assertFalse(self.fine(there_and_back))
        self.assertTrue(self.fine(judged(rows(UP, OVER, DOWN, (40, 150, 5.2, 0, 5.2, REST | 1)))))         # the most of an honest run

    def test_turned_on_the_table(self):
        z = rows(UP, OVER, DOWN, (40, 150, 0, 0, 38, HOLD | REST), (20, 150, 0, 0, 38, REST))
        self.assertEqual([self.fine(judged(z, headed=h)) for h in (True, False)], [False, True])
        z[:, 4] = np.angle(np.exp(1j * (z[:, 4] + 3.1)))                           # over the seam at 180 degrees
        self.assertAlmostEqual(judged(z)["turned_deg"], 38., delta=.1)

    def test_never_carried(self):
        """Pushed all the way; the same with a hop for the gate that wants to see a lift; with a hop at the goal; with both."""
        hop, land = [(20, 0, 0, 45, 0, HOLD), (20, 0, 0, 0, 0, HOLD)], [(20, 150, 0, 12, 0, HOLD), (20, 150, 0, 0, 0, HOLD)]
        drag, end = (100, 150, 0, .4, 0, HOLD), (20, 150, 0, 0, 0, REST)
        for parts, name in (([drag, end], "pushed_mm"), ([*hop, drag, end], "pushed_mm"), ([drag, *land, end], "slid_mm"), ([*hop, drag, *land, end], "dragged_mm")):
            z = judged(rows(*parts))
            self.assertAlmostEqual(z[name], 150., delta=2.)
            self.assertFalse(self.fine(z), name)
        nudged = judged(rows((20, 20, 0, 0, 0, REST | 1), (50, 20, 0, 60, 0, HOLD), OVER, DOWN, end))          # moved by 20 mm before the grip, then carried
        self.assertTrue(self.fine(nudged))
        self.assertAlmostEqual(nudged["slid_mm"], 20., delta=1.)

    def test_a_trembling_article_makes_no_way(self):
        r = rows(UP, OVER, DOWN, (2000, 150, 0, 0, 0, REST))
        r[:, 1:3] += np.random.default_rng(1).normal(scale=1e-4, size=(len(r), 2))
        self.assertEqual(judged(r)["slid_mm"], 0.)

    def test_a_brush_may_slide_while_it_is_held(self):
        wipe = [(50, 0, 0, 60, 0, HOLD), (50, 0, 0, 0, 0, HOLD | REST), (50, 75, 0, 0, 0, HOLD | REST)]
        self.assertTrue(self.fine(judged(rows(*wipe, (50, 0, 0, 0, 0, HOLD | REST), (20, 0, 0, 0, 0, REST)), "wiped")))
        for bits in (REST | 1, REST | 3, REST | 3 | way.SHUT[0] | 64, REST | way.OTHER | 64):          # a finger, two of an open hand, a fist, the palm
            z = judged(rows(*wipe, (20, 75, 0, 0, 0, REST), (50, 0, 0, 0, 0, bits)), "wiped")
            self.assertAlmostEqual(z["pushed_mm"], 75., delta=1.)
        z = judged(rows((50, 75, 0, 0, 0, REST | 1)), "wiped")          # never held
        self.assertEqual((round(z["pushed_mm"]), round(z["slid_mm"]), z["from_s"]), (75, 75, 0.))

    def test_a_pinch_takes_no_push_back(self):
        """A finger pushes for 40 mm and the hand closes on it for a moment, once at the end, twice on the way: brush and drawer."""
        for kind, held, finger in (("wiped", HOLD | REST, REST | 1), ("rail", 1 | 64, 1)):
            begin = [(50, 0, 0, 0, 0, held), (50, 60, 0, 0, 0, held)]
            for pushes in ([(40, 100, 0, 0, 0, finger), (10, 100, 0, 0, 0, held)], [(20, 80, 0, 0, 0, finger), (10, 80, 0, 0, 0, held), (20, 100, 0, 0, 0, finger), (10, 100, 0, 0, 0, held)]):
                z = judged(rows(*begin, *pushes), kind, False)
                self.assertAlmostEqual(z["pushed_mm"], 40., delta=2.1)
                self.assertFalse(self.fine(z))
                self.assertEqual((z["from_s"], z["push"]["held"]), (.005, False))
            self.assertTrue(self.fine(judged(rows(*begin, (20, 63.7, 0, 0, 0, finger), (10, 63.7, 0, 0, 0, held)), kind, False)))       # the most of an honest run
        # Before the first hold it counts by LOW_MM, as for a cup.
        for mm, fine in ((45, True), (52, False)):
            z = judged(rows((50, mm, 0, 0, 0, REST | 1), (50, mm + 80, 0, 0, 0, HOLD | REST)), "wiped")
            self.assertEqual((z["pushed_mm"], self.fine(z)), (0., fine))
            self.assertAlmostEqual(z["slid_mm"], mm, delta=1.)

    def test_a_hand_that_hardly_closes_does_not_hold(self):
        """The bit "sent to close" needs a force."""
        class Bot:
            task = SimpleNamespace(pad=[{1, 2}], handle={0}, furniture=True, object={0}, item=SimpleNamespace(xmat=np.eye(3).ravel(), xpos=np.zeros(3)))
            v = SimpleNamespace(geom_xpos=np.zeros((4, 3)), qpos=np.full(4, .03))
            servo, mon = SimpleNamespace(gap_q=[0, 1, 2, 3]), SimpleNamespace(robot={1, 2})
        for force, held in ((0., False), (1., False), (4.9, False), (5., True), (6., True), (24., True)):
            watch, bot = way.Way(), Bot()
            bot.sent = SimpleNamespace(jaw=dict(a=SimpleNamespace(force_N=force)))
            watch(bot, 0., "Pull", "a", [(1, 0)])
            self.assertEqual(bool(way.held(np.array(watch.rows)[:, 6].astype(int), "rail")[0]), held, force)
        self.assertGreater(min(skills_furniture.EFFORT, 9.), way.FIRM_N)            # what the planners ask for: bar, and the least default for a brush

    def test_pulled_on_its_edge(self):
        """Its middle is as high as it likes: what counts is how often it met something on its way."""
        over = lambda n: [(1 if k % 2 else 12, 20. * (k // 2 + 1), 0, 20, 0, HOLD | REST * (k % 2)) for k in range(2 * n)]
        for n, fine in ((0, True), (1, True), (3, True), (4, False), (8, False)):
            z = judged(rows((50, 0, 0, 20, 0, HOLD), *over(n), (50, 20. * n, 0, 30, 0, HOLD), (100, 200, 0, 30, 0, HOLD), (50, 200, 0, 0, 0, HOLD), (20, 200, 0, 0, 0, REST)))
            self.assertEqual((self.fine(z), z["dragged_mm"]), (fine, 0.), (n, z))
            self.assertEqual(z["scrapes"], n)
        # A dish that is laid on its rim to turn it, or a jar that leans on something while it stays there, makes no way.
        self.assertLessEqual(judged(rows(UP, (100, 150, 0, 20, 0, HOLD), (400, 150, 0, 20, 0, HOLD | REST), (50, 150, 0, 0, 0, HOLD), (20, 150, 0, 0, 0, REST)))["scrapes"], 2)

    def test_the_ticks_say_the_same(self):
        """Rows that were kept give the same numbers again, in the form of today and in that of the first batch, which had no part."""
        r = rows(UP, OVER, DOWN, (20, 150, 0, 0, 0, REST), (40, 150, 35, 0, 0, REST | 1, 7), (20, 150, 35, 0, 0, REST))
        want = judged(r)
        for n in (8, 7):
            packed = base64.b64encode(zlib.compress(r[:, :n].astype("<f4").tobytes())).decode()
            got = way.again(made(way=None, track=packed))
            self.assertEqual({k: v for k, v in got.items() if k != "push"}, {k: v for k, v in want.items() if k != "push"})
            self.assertEqual(got["push"]["t"], want["push"]["t"])

    def test_a_drawer_is_pulled_by_a_hand_that_is_shut(self):
        hooked = 1 | 64
        self.assertTrue(self.fine(judged(rows((100, 150, 0, 0, 0, hooked), (20, 150, 0, 0, 0, FREE)), "rail", False)))
        self.assertTrue(self.fine(judged(rows((100, 150, 0, 0, 0, 4 | 8 | 128), (20, 152, 0, 0, 0, FREE)), "rail", False)))
        for bits in (1, 64, 3, way.OTHER | 64):         # an open finger, a shut hand that has no pad on the bar, an open hand around it, the palm
            z = judged(rows((60, 100, 0, 0, 0, hooked), (40, 130, 0, 0, 0, bits)), "rail", False)
            self.assertAlmostEqual(z["pushed_mm"], 30., delta=2.1)

    def test_a_simulation_that_broke(self):
        r = rows(UP, OVER)
        r[-5:, 1:6] = np.nan
        json.dumps(judged(r))
        self.assertEqual(way.Way().report(), way.NOTHING)


PRESS = lambda n, part="place", t=13.: dict(limit_N=10., weight_N=1.5, deep_ms=0., peak_N=n, push_N=n, over_ms=1., part=part, parts={part: dict(peak_N=n, push_N=n, over_ms=1., t=t, phase="Release", thing="surface")})
HARD = dict(kind="room", part="apalm", thing="case", start=4., peak_N=600.)
FAR = dict(STILL, pushed_mm=34.7, slid_mm=34.6, from_s=11.7, push=dict(t=12.3, phase="Release", part="alpad", held=True))


class Rules(unittest.TestCase):
    three = lambda self, r: (r["delivered"], r["strict"], r["delivered_with_touch"])

    def test_a_push_costs_the_headline_alone(self):
        for name, limit in (("pushed_mm", verdict.PUSH_MM), ("turned_deg", verdict.TURN_DEG), ("dragged_mm", verdict.DRAG_MM), ("slid_mm", verdict.LOW_MM), ("scrapes", verdict.SCRAPES)):
            for more, fine in ((0, True), (1, False)):
                r = run(hits=[], way=dict(STILL, **{name: limit + more}))
                self.assertEqual((self.three(r), r["cause"]), ((True, True, fine), "none" if fine else "carrying"), name)
        r = run(hits=[], way=FAR)
        self.assertEqual([verdict.headline(r, rule=n) for n in range(3)], [True, True, False])
        old = verdict.by(r, 1)
        self.assertEqual((self.three(old), old["cause"], old["metrics"]["hits"], self.three(r)), ((True,) * 3, "none", [], (True, True, False)))

    def test_let_go_too_far_away(self):
        """robot/home.py asks for the 25 mm at the end, the headline as the hand opens too. A drawer has no such place."""
        for off, fine in ((22.8, True), (25., True), (25.1, False), (31., False)):
            r = run(hits=[], way=STILL, off=off)
            self.assertEqual((self.three(r), r["cause"]), ((True, True, fine), "none" if fine else "carrying"), off)
        self.assertEqual(self.three(run(hits=[], off=31.)), (True,) * 3)                        # a record from before the rule keeps its verdict
        r = run(hits=[], way=STILL, task="drawer", press=dict(furniture=True))
        r["metrics"]["observed"]["at_release"] = None
        self.assertTrue(verdict.judge(r)["delivered_with_touch"])

    def test_delivered_and_strict_know_nothing_of_it(self):
        """Lead's decision of 24 December: whatever way, press and place as the hand opens say, these two columns are what they were."""
        ways = [None, STILL, FAR, dict(STILL, slid_mm=80.), dict(STILL, scrapes=9), dict(STILL, dragged_mm=99.), dict(STILL, turned_deg=90.), {k: v for k, v in FAR.items() if k != "scrapes"}]
        ends = [(), [("place", 16.)], [("collision", 4.)], [("tip", 9.)], [("park", 5.)], [("release", 16.)], [("schedule", 9.)], [("deep_contact", 9.)]]
        for events, task, off, hits in itertools.product(ends, ("mug", "palmbrush", "drawer"), (0., 31.), ([], [HARD])):
            plain = made(events, task=task, off=off, hits=hits)
            for w, n in itertools.product(ways, (None, 0., 29., 7000.)):
                more = dict(way=w) if w else {}
                r = made(events, task=task, off=off, hits=hits, **more, **dict(press=PRESS(n)) if n is not None else {})
                self.assertEqual(self.three(r)[:2], self.three(plain)[:2])
                self.assertLessEqual(r["delivered_with_touch"], plain["delivered_with_touch"])   # and the headline can only lose by them
                self.assertEqual(self.three(verdict.by(r, 1)), self.three(plain))
                self.assertEqual(verdict.by(r, 1)["cause"], plain["cause"])

    def test_the_stored_baselines_keep_every_verdict(self):
        """All runs of base03 and p3d-steps, judged again today: the four fields that the scorer of that day wrote."""
        found = [b for b in ("base03", "p3d-steps") if (store.HOME / "results" / f"{b}.jsonl").exists()]
        if not found:
            self.skipTest("the results are not on this machine")
        for b, n in (("base03", 1200), ("p3d-steps", 1500)):
            if b not in found:
                continue
            runs = table.load([b])[0]
            self.assertEqual(len(runs), n)
            for r in runs:
                keep = ("delivered_with_touch", "delivered", "strict", "cause")
                was = [r[k] for k in keep]
                self.assertEqual([verdict.judge(r)[k] for k in keep], was, (b, table.who(r), r["request"]["index"]))

    def test_a_brush_has_a_limit_in_every_phase(self):
        for task, n, fine in (("palmbrush", 28.4, True), ("palmbrush", 28.6, False), ("scrubber", 58., False), ("cup", 58., True)):        # 1.5 N of weight
            for part in ("grasp", "way", "place", "work"):
                r = run(task=task, hits=[], way=STILL, press=PRESS(n, part))
                self.assertEqual(self.three(r), (True, True, fine), (task, n, part))
        self.assertEqual([run(task="palmbrush", hits=[], way=STILL, press=PRESS(58., t=t))["cause"] for t in (4., 6., 9., 13.)], ["reaching", "gripping", "carrying", "releasing"])
        self.assertEqual(self.three(run(task="palmbrush", hits=[], press=PRESS(58.))), (True,) * 3)            # a record from before the rule keeps its verdict

    def test_which_rules_a_run_knows(self):
        self.assertEqual([verdict.rules(r) for r in (run(), run(hits=[]), run(hits=[], way=STILL), run(way=STILL), run(refusal="no_path"))], [0, 1, 2, 0, 2])
        # Without its press a run is not judged by them, nor with the way of round 7, which had no scrapes. It keeps the older verdict.
        seven = {k: v for k, v in FAR.items() if k != "scrapes"}
        for more in (dict(press=None), dict(press=dict(peak_N=3.)), dict(way=seven)):
            r = run(hits=[], **dict(dict(way=FAR), **more))
            self.assertEqual((verdict.rules(r), self.three(r)), (1, (True,) * 3), more)
        r = dict(run(hits=[], way=seven), delivered=False, strict=False, delivered_with_touch=False, cause="carrying")         # as round 7 wrote it
        self.assertEqual((self.three(verdict.by(r, 1)), verdict.by(r, 1)["cause"]), ((True,) * 3, "none"))
        both = run(hits=[HARD], way=FAR)
        self.assertEqual([verdict.headline(both, rule=n) for n in range(3)], [True, False, False])
        self.assertEqual([self.three(verdict.by(both, n)) for n in range(3)], [(True, True, True), (True, True, False), (True, True, False)])

    def test_why_names_the_push(self):
        self.assertEqual(why.first(run(hits=[], way=FAR)), (why.END, [(12.3, why.END, "set down elsewhere and dragged 35 mm over its support by alpad")]))
        self.assertEqual(why.first(run(hits=[], way=dict(STILL, scrapes=9)))[1][0][2], "scraped along something in 9 pieces of its way")
        self.assertIn("let go 31 mm from its goal", why.first(run(hits=[], way=STILL, off=31.))[1][0][2])
        self.assertIn("pressed on its support with 60 N in Release", why.first(run(task="palmbrush", hits=[], way=STILL, press=PRESS(58.)))[1][0][2])


class Tables(unittest.TestCase):
    def batch(self, d, name, far=(), old=(), hits=()):
        """20 requests, both conditions. ``far``: pushed at firstbuild. ``old``: they don't know their way. ``hits``: they hit something."""
        out = []
        for i in range(20):
            runs = []
            for c in ("none", "firstbuild"):
                m = dict(hits=[dict(kind="room", part="apalm", thing="case", start=4., end=4.1, phase="Reach", peak_N=600.)] * (i in hits and c != "none"), hit_count=0, end_s=16., press=dict(PRESS(3.), t=13., phase="Release", thing="surface"),
                         **{} if i in old else dict(way=FAR if i in far and c != "none" else dict(STILL, pushed_mm=1.5), steps_s=2. + i, step_max_ms=3., step_max_at=5, make_s=.1))
                r = run(**m)
                r["request"].update({k: v for k, v in sets.identity(sets.DEV, i).items() if k in r["request"]}, task="mug", seed=i, salt="s")
                r["condition"]["name"] = c
                r["hashes"]["final"] = "f"
                runs.append(r)
            out.append(json.dumps(dict(status="done", commit="c" * 40, machine="m", params={}, record=dict(runs=runs))) + "\n")
        path = Path(d) / name
        path.write_text("".join(out))
        return str(path)

    def test_the_table_says_what_the_rules_took(self):
        with tempfile.TemporaryDirectory() as d:
            runs, bad = table.load([self.batch(d, "a", far=(2, 5))])
            self.assertIsNone(table.even(runs)[1])
            text = table.text(table.summary(runs), runs, bad)
            self.assertIn("2 of 40 executed runs pushed or dragged it, 0 let it go too far away, 0 pressed too hard\nTHESE RULES TOOK 2 RUNS FROM THE HEADLINE (known, firstbuild: 2, 5), and none from delivered or strict, which don't ask for them; the most in a run of the headline 1.5 mm", text)
            self.assertIn("all steps of a run together 11.5 s in the median, 21.0 s at most (known, firstbuild, mug 19), at most 131% of the run's own time", text)
            self.assertEqual([table.compact(runs[5])[k] for k in ("way", "steps_s", "tool_N")], [FAR, 4., None])
            # One run that does not know its way takes the others along, but hits still count.
            runs, bad = table.load([self.batch(d, "b", far=(2, 5), old=(7,), hits=(9,))])
            even, note = table.even(runs)
            self.assertIn("PUSHES NOT COUNTED: 2 of 40 executed runs", note)
            self.assertEqual(sum(r["delivered_with_touch"] for r in even), 39)
            text = table.text(table.summary(even), even, bad, note=note)
            self.assertIn(note, text)
            self.assertIn("THE RULE FOR HARD HITS TOOK 1 RUNS FROM THE HEADLINE (known, firstbuild: 9)", text)
            self.assertIn("not recorded in 2 of 40 runs", text)

    def test_a_comparison_has_one_rule(self):
        with tempfile.TemporaryDirectory() as d:
            new, other, old = (compare.runs_of(self.batch(d, n, **more)) for n, more in (("a", dict(far=(2, 5))), ("b", dict(far=(3,), hits=(4,))), ("c", dict(far=(1,), old=(7,), hits=(4,)))))
            z = compare.pair(new, other)
            self.assertEqual([z[k] for k in ("a", "b", "rule", "taken_by_hits", "taken_by_way")], [18, 18, compare.RULES[2], [0, 1], [2, 1]])
            z = compare.pair(new, old)
            self.assertEqual([z[k] for k in ("a", "b", "rule", "taken_by_hits", "taken_by_way")], [20, 19, compare.RULES[1], [0, 1], None])
            text = compare.text(dict(z, names=("a", "c"), comparisons=1))
            self.assertIn("because 2 of 40 executed runs of the second don't know how the article came to its place or how hard it was pressed: PUSHES LEFT OUT ON BOTH SIDES", text)
            self.assertEqual([compare.pair(new, other, rule=n)["b"] for n in range(3)], [20, 19, 18])
            with contextlib.redirect_stdout(io.StringIO()) as out:                  # one rule for the whole call
                compare.main([f"{d}/a", f"{d}/b", "--also", f"{d}/a", f"{d}/c"])
            self.assertEqual(out.getvalue().count("PUSHES LEFT OUT ON BOTH SIDES"), 2)

    def test_the_regression_names_what_the_new_rules_changed(self):
        with tempfile.TemporaryDirectory() as d:
            old = regress.rows(self.batch(d, "old", old=range(20)))[0]
            old = {k: {n: v for n, v in r.items() if n != "way"} for k, r in old.items()}
            reference = Path(d) / "reference.json"
            reference.write_text(json.dumps(dict(commit="c" * 40, with_touch=dict(none=20, firstbuild=20), runs=old)))
            with patch.object(regress, "REFERENCE", reference), patch("sys.argv", ["regress", "check", self.batch(d, "new", far=(2,))]), contextlib.redirect_stdout(io.StringIO()) as out, self.assertRaises(SystemExit):
                regress.main()
            self.assertIn("same final state in 40 of 40 runs; 1 verdicts changed, 1 of them because pushes and pressed brushes count now", out.getvalue())


if __name__ == "__main__":
    unittest.main()
