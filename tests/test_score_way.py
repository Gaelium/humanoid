"""Carried or pushed: score/way.py and the two rules of 24 December 2026 on made-up ways. The runs with physics are the tricks (python -m score.tricks)."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from score import compare, regress, sets, table, verdict, way, why
from tests.test_score_verdict import run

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


def judged(r, kind="loose", headed=True):
    return way.judge(r, kind, headed, lambda i: f"phase of {i}", lambda g: f"geom{int(g)}")


UP, OVER, DOWN = (50, 0, 0, 60, 0, HOLD), (100, 150, 0, 60, 0, HOLD), (50, 150, 0, 0, 0, HOLD)


class Ways(unittest.TestCase):
    def fine(self, z):
        return not verdict.pushed(dict(metrics=dict(way=z)))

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
            self.assertAlmostEqual(z["pushed_mm"], 75., delta=.1)
        self.assertAlmostEqual(judged(rows((50, 75, 0, 0, 0, REST | 1)), "wiped")["pushed_mm"], 75., delta=.1)      # never held

    def test_a_drawer_is_pulled_by_a_hand_that_is_shut(self):
        hooked = 1 | 64
        self.assertTrue(self.fine(judged(rows((100, 150, 0, 0, 0, hooked), (20, 150, 0, 0, 0, FREE)), "rail", False)))
        self.assertTrue(self.fine(judged(rows((100, 150, 0, 0, 0, 4 | 8 | 128), (20, 152, 0, 0, 0, FREE)), "rail", False)))
        for bits in (1, 64, 3, way.OTHER | 64):         # an open finger, a shut hand that has no pad on the bar, an open hand around it, the palm
            z = judged(rows((60, 100, 0, 0, 0, hooked), (40, 130, 0, 0, 0, bits)), "rail", False)
            self.assertAlmostEqual(z["pushed_mm"], 30., delta=1.)

    def test_a_simulation_that_broke(self):
        r = rows(UP, OVER)
        r[-5:, 1:6] = np.nan
        json.dumps(judged(r))
        self.assertEqual(way.Way().report(), way.NOTHING)


PRESS = lambda n, part="place", t=13.: dict(limit_N=10., weight_N=1.5, peak_N=n, push_N=n, over_ms=1., part=part, parts={part: dict(peak_N=n, push_N=n, over_ms=1., t=t, phase="Release", thing="surface")})
FAR = dict(STILL, pushed_mm=34.7, slid_mm=34.6, from_s=11.7, push=dict(t=12.3, phase="Release", part="alpad", held=True))


class Rules(unittest.TestCase):
    three = lambda self, r: (r["delivered"], r["strict"], r["delivered_with_touch"])

    def test_a_push_costs_all_three(self):
        for name, limit in (("pushed_mm", verdict.PUSH_MM), ("turned_deg", verdict.TURN_DEG), ("dragged_mm", verdict.DRAG_MM), ("slid_mm", verdict.LOW_MM)):
            for more, fine in ((0., True), (.1, False)):
                r = run(hits=[], way=dict(STILL, **{name: limit + more}))
                self.assertEqual((self.three(r), r["cause"]), ((fine,) * 3, "none" if fine else "carrying"), name)
        r = run(hits=[], way=FAR)
        self.assertEqual([verdict.headline(r, rule=n) for n in range(3)], [True, True, False])
        old = verdict.by(r, 1)
        self.assertEqual((self.three(old), old["cause"], old["metrics"]["hits"], self.three(r)), ((True,) * 3, "none", [], (False,) * 3))

    def test_a_brush_has_a_limit_in_every_phase(self):
        for task, n, fine in (("palmbrush", 28.4, True), ("palmbrush", 28.6, False), ("scrubber", 58., False), ("cup", 58., True)):        # 1.5 N of weight
            for part in ("grasp", "way", "place", "work"):
                r = run(task=task, hits=[], way=STILL, press=PRESS(n, part))
                self.assertEqual(self.three(r), (fine,) * 3, (task, n, part))
        self.assertEqual([run(task="palmbrush", hits=[], way=STILL, press=PRESS(58., t=t))["cause"] for t in (4., 6., 9., 13.)], ["reaching", "gripping", "carrying", "releasing"])
        self.assertEqual(self.three(run(task="palmbrush", hits=[], press=PRESS(58.))), (True,) * 3)            # a record from before the rule keeps its verdict

    def test_which_rules_a_run_knows(self):
        self.assertEqual([verdict.rules(r) for r in (run(), run(hits=[]), run(hits=[], way=STILL), run(way=STILL), run(refusal="no_path"))], [0, 1, 2, 0, 2])
        hit = dict(kind="room", part="apalm", thing="case", start=4., peak_N=600.)
        both = run(hits=[hit], way=FAR)
        self.assertEqual([verdict.headline(both, rule=n) for n in range(3)], [True, False, False])
        self.assertEqual([self.three(verdict.by(both, n)) for n in range(3)], [(True, True, True), (True, True, False), (False,) * 3])

    def test_why_names_the_push(self):
        self.assertEqual(why.first(run(hits=[], way=FAR)), (why.END, [(12.3, why.END, "set down elsewhere and dragged 35 mm over its support by alpad")]))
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
            self.assertIn("2 of 40 executed runs pushed or dragged it, 0 pressed too hard\nTHESE RULES TOOK 2 RUNS FROM THE HEADLINE (known, firstbuild: 2, 5), 2 from delivered and 2 from strict; the most in a run of the headline 1.5 mm", text)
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
            self.assertIn("because 2 of 40 executed runs of the second don't know how the article came to its place: PUSHES LEFT OUT ON BOTH SIDES", text)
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
