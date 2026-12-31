"""The list with a hand that hardly shows and a hand that isn't built as its model (plant/strange8.py): its arms and how it reads a look. Made-up records, no physics."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest import mock

from plant import strange8 as s
from plant import trial8
from simq import store

look = lambda at, hand, off, used=True, points=900, rest=.4, firm=.1: dict(at=at, hand=hand, off_mm=off, points=points, rest_mm=rest, firm=firm, used=used)
true = lambda a, b=(0., 0., 0.): dict(t=1., true_mm=dict(a=list(a), b=list(b)))
run = lambda looks, true, trim=None: dict(metrics=dict(sight=true, controller=dict(sight=dict(looks=looks, **({"trim_mm": trim} if trim else {})))))


class Strange(unittest.TestCase):
    def test_the_arms_are_those_of_the_trial_and_differ_by_one_setting(self):
        a, plain = s.arms(), lambda x: json.loads(json.dumps(x))
        self.assertEqual((a["c7"][0], a["sight"][0]), (plain(trial8.arm([])), plain(trial8.arm(["sight"]))))
        self.assertEqual(a["gloss"][0], dict(a["sight"][0], gloss=.7))
        self.assertEqual(a["bulk"][0]["options"].pop("sight"), dict(skip=["shelf"], bulk=.002))
        self.assertEqual(a["bulk"][0], dict(a["sight"][0], options={k: v for k, v in a["sight"][0]["options"].items() if k != "sight"}))

    def test_the_list_holds_what_the_rule_says(self):
        z = json.loads(s.FILE.read_text())
        every = [tuple(k) for k in z["plain"] + z["hard"]]
        self.assertEqual((len({s.task(k) for k in z["plain"]}), len({s.task(k) for k in z["hard"]}), len({*every})), (s.PLAIN, s.HARD, s.PLAIN + s.HARD))
        self.assertNotIn("shelf", {s.task(k) for k in every})
        self.assertLessEqual({k[0] for k in every}, {*s.SETS})
        self.assertEqual(len([*s.jobs()]), 96)

    def test_two_stops_of_the_same_name_are_two_looks(self):
        """A hand that was not found at the first stop looks again at the next one, and both are called Reach."""
        r = run([look("Reach", "a", [1., 0., 0.], False, points=100), look("Reach", "a", [2., 0., 0.]), look("Enter", "a", [3., 0., 5.])], [true((9., 0., 0.)), true((2., 0., 0.)), true((3., 0., 0.))], dict(a=[-3., 0., -5.]))
        self.assertEqual([(x["place"], x["off"], x["used"], x["why"]) for x in s.looks(r)], [(0, 8., False, "too few points"), (1, 0., True, None), (2, 5., True, None)])
        self.assertEqual(s.goes(r), dict(a=(5., 3.)))

    def test_two_hands_at_one_stop_are_one_look(self):
        r = run([look("Reach", "a", [1., 0., 0.]), look("Reach", "b", [0., 1., 0.]), look("Enter", "a", [1., 0., 0.]), look("Enter", "b", [0., 12., 0.], False)], [true((1., 0., 0.), (0., 1., 0.)), true((1., 0., 0.), (0., 12., 0.))], dict(a=[-1., 0., 0.], b=[0., -1., 0.]))
        self.assertEqual([x["place"] for x in s.looks(r)], [0, 0, 1, 1])
        self.assertEqual(s.looks(r)[3]["why"], "differs from the first")
        self.assertEqual(s.goes(r), dict(a=(0., 1.), b=(11., 12.)))             # the refused look was right, and the first one stays in force

    def test_a_look_that_fits_badly_by_less_than_the_record_shows_is_not_laid_at_the_rule_of_8_mm(self):
        """The record has .70 mm for .7004 mm. Such a look passes every test that can be read off, and only its distance to the correction in force tells which of the two refused it."""
        for off, why in (([7.9, 0., 0.], "fits badly"), ([9.1, 0., 0.], "differs from the first")):
            r = run([look("Reach", "a", [1., 0., 0.]), look("Enter", "a", off, False, rest=.7)], [true((1., 0., 0.)), true((9., 0., 0.))], dict(a=[-1., 0., 0.]))
            self.assertEqual(s.looks(r)[1]["why"], why)
        r = run([look("Reach", "a", [9., 0., 0.], False, rest=.7)], [true((9., 0., 0.))])
        self.assertEqual((s.looks(r)[0]["why"], s.looks(r)[0]["stayed"], s.refused(r)), ("fits badly", None, []))           # nothing was in force yet

    def test_a_refused_look_is_held_against_what_stayed_in_force_at_the_same_stop(self):
        """The arm has moved on between the stops: the first look was right where it was taken, and its correction is 8.5 mm off at Enter. Hand b was moved by what the other one saw."""
        at = [true((1., 0., 0.), (1., 0., 0.)), true((9.5, 0., 0.), (12., 0., 0.))]
        r = run([look("Reach", "a", [1., 0., 0.]), look("Enter", "a", [9.2, 0., 0.], False), look("Enter", "b", [11., 0., 0.], False)], at, dict(a=[-1., 0., 0.], b=[-1., 0., 0.]))
        a, b = s.refused(r)
        self.assertEqual([round(a[k], 3) for k in ("off", "stayed", "first")], [.3, 8.5, 0.])
        self.assertEqual((b["hand"], round(b["off"], 3), round(b["stayed"], 3), b["first"]), ("b", 1., 11., None))

    def test_the_rule_is_read_over_lists_with_both_cameras_apart_and_no_look_twice(self):
        def job(n, condition, off, ok, **world):
            r = run([look("Reach", "a", [1., 0., 0.]), look("Enter", "a", off, False)], [true((1., 0., 0.)), true((10., 0., 0.))], dict(a=[-1., 0., 0.]))
            return dict(job=n, params=world, record=dict(runs=[dict(r, request=dict(set="dev150", index=5, task="cup"), condition=dict(name=condition), delivered_with_touch=ok, options={})]))
        rows = [job("1", "mid", [9.5, 0., 0.], True), job("2", "mid", [9.5, 0., 0.], False), job("3", "mid-turned", [21., 0., 0.], False), job("4", "firstbuild", [9.6, 0., 0.], True, world=dict(turned=True)), job("5", "none", [2., 0., 0.], True)]
        with tempfile.TemporaryDirectory() as d, mock.patch.object(store, "HOME", Path(d)):
            (Path(d) / "results").mkdir()
            (Path(d) / "results" / "x.jsonl").write_text("".join(json.dumps(x) + "\n" for x in rows))
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                self.assertEqual(len(s.rule("x")), 3)
        text = out.getvalue()
        self.assertIn("all: 3 looks in 3 runs of 1 requests; nearer to the truth than what stayed in force 2 of 3", text)
        self.assertIn("moved camera or no error: 1 looks in 1 runs of 1 requests; nearer to the truth than what stayed in force 1 of 1, in the middle by 8.5 mm; of these with a first look of their own 1 of 1; runs delivered all the same 0, in one of two arms 1", text)
        self.assertIn("turned camera: 2 looks in 2 runs of 1 requests; nearer to the truth than what stayed in force 1 of 2", text)
        self.assertIn("cup dev150 5 mid, x, hand a: refused 0.5 mm off, stayed 9.0, first look 0.0 where it was taken, delivered yes and no", text)

    def test_the_log_has_the_counts_that_the_reader_gives(self):
        """Three lines of attempts.jsonl are on this rule. Each says how many looks and how many were nearer, and those with both cameras add up."""
        import re
        log = [json.loads(x) for x in (Path(__file__).resolve().parents[1] / "attempts.jsonl").read_text().splitlines()]
        some = [x for x in log if x["idea"].startswith("round 8") and "rule of 8 mm in control/sight.py" in x["idea"]]
        self.assertEqual(len(some), 3)
        for x in some[1:]:
            n, good, a, b, c, d = map(int, re.search(r"(\d+) second looks.*?nearer to the truth than what stayed in force in (\d+) of \1, moved camera (\d+) of (\d+), turned camera (\d+) of (\d+)", x["counts"]).groups())
            self.assertEqual((good, n), (a + c, b + d))

    def test_a_stop_without_a_frame_and_a_run_without_looks(self):
        r = run([dict(at="Reach", why="no frame"), look("Enter", "a", [1., 0., 0.], False, firm=.001)], [true((1., 0., 0.))])
        self.assertEqual([x["why"] for x in s.looks(r)], ["no frame", "seen flat on"])
        self.assertEqual((s.looks(dict(metrics={})), s.goes(dict(metrics={}))), ([], {}))


if __name__ == "__main__":
    unittest.main()
