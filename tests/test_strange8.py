"""The list with a hand that hardly shows and a hand that isn't built as its model (plant/strange8.py): its arms and how it reads a look. Made-up records, no physics."""
import json
import unittest

from plant import strange8 as s
from plant import trial8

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

    def test_a_stop_without_a_frame_and_a_run_without_looks(self):
        r = run([dict(at="Reach", why="no frame"), look("Enter", "a", [1., 0., 0.], False, firm=.001)], [true((1., 0., 0.))])
        self.assertEqual([x["why"] for x in s.looks(r)], ["no frame", "seen flat on"])
        self.assertEqual((s.looks(dict(metrics={})), s.goes(dict(metrics={}))), ([], {}))


if __name__ == "__main__":
    unittest.main()
