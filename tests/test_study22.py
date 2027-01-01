"""The third form of sight (setting sent, control/sight.py, Anew): off by default, where the joints lie after a way that the program doesn't know, what it changes and what it leaves. And the lists of study 22. No simulator."""
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from control import fitted, sight
from study22 import lists, loop
from tests.test_fitted import AHEAD, CAM, arm

PLAY = np.r_[0., np.full(5, .006)]
ONE = np.r_[0., np.full(5, .05)]


def form(ways, robot):
    """The second form on a made-up robot that has seen the offset t; ways: {hand: f(s of the program) -> joints}, the grips at 1 s and at 3 s"""
    M, home = robot.dt["a"], robot.tcp["a"]
    kin = SimpleNamespace(fk=lambda q: (home + M @ np.asarray(q), np.eye(3)), nudge=lambda q, d: (np.asarray(q) + np.r_[d[2], d[1], d[0], 0., 0., 0.], True))
    prog = SimpleNamespace(segments=[SimpleNamespace(name="Enter", grip="", t0=0., t1=1.), SimpleNamespace(name="Grip", grip="a", t0=1., t1=2.), SimpleNamespace(name="Receive", grip="", t0=2., t1=3.), SimpleNamespace(name="Share", grip="ab", t0=3., t1=4.)],
                           at=lambda s: (0, (ways["a"](s), ways["b"](s)), 0., 0, 0))
    with patch.object(fitted, "Robot", lambda *a, **k: robot):
        out = fitted.Second(prog, dict(a=kin, b=kin), None, CAM, sight.HAND, sight.MOUNT)
    return out, M


class Reckoned(unittest.TestCase):
    """What is told with a way aside, and once more from the commands: which goals of the joints are gone through, in which order, and that the play at their end is what counts"""

    def told(self, ask):
        robot, seen = arm(AHEAD), []
        f, M = form(dict(a=lambda s: np.zeros(6), b=lambda s: np.zeros(6)), robot)
        f.memory.x[:3] = t = np.array([.007, -.005, .004])
        plain = fitted.ahead

        def spied(kin, path, q, off):
            seen.append(([np.array(x) for x in path], off.copy(), plain(kin, path, q, off)))
            return seen[-1][2]
        with patch.object(fitted, "ahead", spied):
            out = ask(f, robot)
        (path, off, last), = seen
        np.testing.assert_allclose(out, t + M @ last, atol=1e-9)
        return path, off, last, t + M @ off

    def test_a_way_out_and_back(self):
        none, *_ = self.told(lambda f, r: f.told("a", r, 0., np.zeros(6), -PLAY, np.zeros(3)))
        for way in (1., -1.):                       # the program keeps the joints that turn where they are, the hand goes out and comes back by itself
            path, _, last, _ = self.told(lambda f, r: f.told("a", r, 0., np.zeros(6), -PLAY, np.zeros(3), aside=(.5, [way * ONE, np.zeros(6)])))
            np.testing.assert_allclose(np.array(path[19:21]) - none[-1], [way * ONE, np.zeros(6)], atol=1e-12)     # with the correction, after what the program does until .5 s
            np.testing.assert_allclose(path[:19] + path[21:], none)
            np.testing.assert_allclose(last[3:], way * PLAY[3:])                         # they come back from above and stay there, or from below
        _, _, last, _ = self.told(lambda f, r: f.told("a", r, 0., np.zeros(6), -PLAY, np.zeros(3)))
        np.testing.assert_allclose(last[3:], -PLAY[3:])

    def test_from_the_readings_of_now(self):
        for side in (1., -1.):                      # as the hand's own way has left them
            path, off, last, now = self.told(lambda f, r: f.anew("a", .5, 0., np.zeros(6), side * PLAY, np.array([-.007, .005, .003]), True))
            np.testing.assert_allclose(off, side * PLAY)
            np.testing.assert_allclose(last[3:], side * PLAY[3:])
            np.testing.assert_allclose([x[0] for x in path], .003)                       # at the height that the touch has found, whatever the looks say
            np.testing.assert_allclose(path[-1][1:3], -now[1::-1])
        path, *_, now = self.told(lambda f, r: f.anew("b", 2.5, 0., np.zeros(6), PLAY, np.zeros(3), False))
        np.testing.assert_allclose(path[-1][:3], -now[::-1])


class Hands(unittest.TestCase):
    """The part Anew with a controller made by hand"""

    def made(self, names, grips, goals, told):
        calls = []
        segments = [SimpleNamespace(name=n, grip=g, t0=float(i), t1=i + 1.) for i, (n, g) in enumerate(zip(names, grips))]
        ctl = SimpleNamespace(prog=SimpleNamespace(segments=segments), parts=[], log={}, n=100, k=0, step_s=.005, attempt=1, arms="ab", plain=SimpleNamespace(base=(0., 0.), q={k: np.zeros(6) for k in "ab"}), reading=SimpleNamespace(q={k: np.zeros(6) for k in "ab"}),
                              trim={k: np.array([*(goals[k][:2] if k in goals else (0., 0.)), .005, 0.]) for k in "ab"}, shift={k: np.zeros(3) for k in "ab"}, moved=lambda k, q, trim, shift: (q, 0), wait=lambda label: "+" + label)

        def glide(label, to):
            for k, v in to.items():
                ctl.trim[k] = v.copy()
            yield "+" + label
        ctl.glide = glide
        eyes = SimpleNamespace(at="Enter", arms="ab", feel=None, form=SimpleNamespace(anew=lambda k, *a: calls.append((k, a[-1])) or told[k]), goals={k: np.array(v) for k, v in goals.items()}, now={k: np.ones(4) for k in goals}, fits={}, left=100,
                               s=sight.Settings(second=True, sent=True, anew=.05), fit=lambda k: "fit " + k, share=lambda k: np.ones(4))
        return sight.Anew(ctl, eyes), ctl, eyes, calls

    def test_a_dish_keeps_the_height_of_the_touch(self):
        part, ctl, eyes, calls = self.made(["Reach", "Enter", "Grip"], ["", "", "ab"], dict(a=(.01, .02, .003, 0.), b=(.0, .0, .003, 0.)), dict(a=np.array([-.012, -.015, .001]), b=np.array([.001, 0., 0.])))
        self.assertEqual(list(part.before("Enter")), [])                      # nobody has moved a hand since sight was done
        ctl.n += 300
        said = list(part.before("Enter"))
        self.assertEqual({*said}, {"+Sight again"})                           # a phase of its own, in which the camera takes no frame, and the time of sight pays for it
        self.assertEqual((len(said), calls), (11, [("a", True), ("b", True)]))
        np.testing.assert_allclose(ctl.trim["a"], (.012, .015, .005, 0.))     # sideways by what is reckoned, in height what the touch has left
        np.testing.assert_allclose(eyes.goals["a"], (.012, .015, .003, 0.))
        self.assertEqual(list(part.before("Enter")), [])                      # once
        self.assertEqual([x["used"] for x in ctl.log["anew"]["hands"]], [True, True])

    def test_the_second_hand_of_a_hand_over_gets_it_on_its_way_and_nothing_waits(self):
        part, ctl, eyes, calls = self.made(["Reach", "Enter", "Grip", "Receive", "Share"], ["", "", "a", "", "ab"], dict(a=(.01, .0, .005, 0.), b=(.01, .0, .005, 0.)), dict(a=np.zeros(3), b=np.array([-.004, .003, -.006])))
        self.assertEqual((part.first, part.later), (["a"], dict(b="Receive")))
        self.assertEqual(list(part.before("Receive")), [])
        self.assertEqual(calls, [("b", False)])
        way = []
        for u in np.linspace(0., 1., 301):
            part.during("Receive", u)
            way.append(ctl.trim["b"].copy())
        np.testing.assert_allclose(way[0], (.01, 0., .005, 0.))
        np.testing.assert_allclose(way[-1], (.004, -.003, .006, 0.), atol=1e-12)
        self.assertLess(np.abs(np.diff(way, axis=0)).max(), 1e-4)             # without a jump
        np.testing.assert_allclose(ctl.trim["a"], (.01, 0., .005, 0.))

    def test_what_is_too_far_is_not_believed(self):
        part, ctl, eyes, _ = self.made(["Reach", "Enter", "Grip"], ["", "", "ab"], dict(a=(.01, .02, .003, 0.)), dict(a=np.array([-1., 0., 0.])))
        ctl.n += 1
        before = ctl.trim["a"].copy()
        list(part.before("Enter"))
        np.testing.assert_allclose(ctl.trim["a"], before)
        self.assertFalse(ctl.log["anew"]["hands"][0]["used"])


class Off(unittest.TestCase):
    def test_by_default_and_only_with_the_second_form(self):
        from plant import candidate8
        self.assertIs(sight.Settings().sent, False)
        self.assertNotIn("sent", str(candidate8.ARMS["r8"]))
        self.assertNotIn("second", str(candidate8.ARMS["r8"]))


class Lists(unittest.TestCase):
    def test_halves(self):
        some = {("x", i): "ab"[i % 2] for i in range(21)}
        half = lists.halves(some)
        self.assertEqual((sum(v == "find" for v in half.values()), {*half}), (11, {*some}))
        self.assertEqual(half, lists.halves(dict(reversed(some.items()))))

    def test_jobs_differ_from_candidate_8_by_the_form_alone(self):
        from plant import candidate8
        p = loop.job(("fresh7", 43), "built")
        sight_ = dict(p["options"]["sight"])
        self.assertEqual((sight_.pop("second"), sight_.pop("sent")), (True, True))
        self.assertEqual((dict(p["options"], sight=sight_), p["planner"]), tuple(loop.json.loads(loop.json.dumps(candidate8.ARMS["r8"][x])) for x in ("options", "planner")))
        self.assertEqual(p["conditions"], lists.SIX)
        self.assertLessEqual({*loop.BUILT}, {*lists.BUILT})


if __name__ == "__main__":
    unittest.main()