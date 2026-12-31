"""Study 17: the option sight and the planner switch nearer, off by default, and in a score since 30 December 2026. The tests of the hand in a made-up picture are those of study 7 (3d31609)."""
import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

import bodies
import control
from control import nearer, sight
from plant import candidate, candidate6, candidate7
from score import controllers, run, sets, verdict
from study17 import jobs


class Hand(unittest.TestCase):
    """A made-up picture: points on the hand's own surface, moved."""

    def model(self):
        from fable.world import World, settings
        q = sets.request("dev150", 1)
        w = World(settings(controllers.brief(q, bodies.settings("outboard155", "broad")), q["room"]))
        w.set(base=(0., 0., 0.))
        return w

    def cloud(self, w, rng, only=None):
        out = []
        for kind, p, R, s in sight.shapes(w.m, w.v, ["apalm", "acarrier", "alpad", "arpad"]):
            x = rng.uniform(-1., 1., (300, 3)) * s
            face = rng.integers(0, 3, 300) if only is None else np.full(300, only)
            x[np.arange(300), face] = np.sign(x[np.arange(300), face]) * s[face]
            out.append(p + x @ R.T)
        return np.concatenate(out)

    def test_finds_what_the_hand_was_moved_by(self):
        with bodies.using("outboard155"):
            w, rng, d = self.model(), np.random.default_rng(1), np.array([.008, -.006, .005])
            f = sight.find(self.cloud(w, rng) + d + rng.normal(0., .001, (1200, 3)), w, "a")
        self.assertLess(np.abs(f["offset"] - d).max(), .0015)
        self.assertGreater(f["firm"], sight.Settings().firm)

    def test_says_when_the_view_holds_it_in_two_directions_only(self):
        with bodies.using("outboard155"):
            w = self.model()
            f = sight.find(self.cloud(w, np.random.default_rng(2), only=1), w, "a")
        self.assertLess(f["firm"], sight.Settings().firm)


class Twice(unittest.TestCase):
    def test_the_second_look_leaves_the_height_from_which_the_hand_feels(self):
        """Spoon dev150 79 stood 8 mm over the table before the entry, was taken down to it by the second look and met it with 50 to 77 N (judge of round 8)."""
        names = [SimpleNamespace(name=x) for x in ("Reach", "Enter", "Grip")]
        ctl = SimpleNamespace(prog=SimpleNamespace(segments=names), arms="a", log={}, plain=object(), step_s=.005, trim={k: np.zeros(4) for k in "ab"}, wait=lambda label: label,
                              reading=SimpleNamespace(look=SimpleNamespace(valid=True, image=1)))

        def glide(label, goals):
            for k, x in goals.items():
                ctl.trim[k][:] = x
            yield label
        ctl.glide = glide
        part = sight.Sight(ctl)
        first, second = np.array([.008, -.004, .005]), np.array([.009, -.004, .004])
        with patch.object(part, "see", side_effect=[{"a": first}, {"a": second}]), patch.object(part, "fit", return_value=np.zeros((1, 5))), patch.object(part, "share", return_value=np.ones(4)):
            list(part.before("Reach"))
            np.testing.assert_array_equal(ctl.trim["a"], [*-first, 0.])
            ctl.trim["a"][2] += .008                        # control/feel.py, during the reach
            list(part.before("Enter"))
        np.testing.assert_allclose(ctl.trim["a"], [*(-second + (0., 0., .008)), 0.], atol=1e-12)


class Off(unittest.TestCase):
    def test_no_candidate_has_it_and_a_score_may(self):
        for options in (candidate.OPTIONS, candidate7.OPTIONS):
            self.assertNotIn("sight", options)
        self.assertEqual({*verdict.STUDY}, {"retry", "look", "eye"})
        p = {k: v for k, v in jobs.job("dev150", 1).items() if k != "study"}
        self.assertTrue(p["options"]["sight"])
        run.scored(p)
        self.assertFalse(verdict.study(p))
        with self.assertRaisesRegex(ValueError, "No scored run has the option look"):
            run.scored(dict(p, options=dict(p["options"], look=True)))

    def test_only_edge_is_missing_from_the_planner(self):
        self.assertEqual(dict(jobs.PLANNER, edge=True), candidate7.PLANNER["camera"])
        self.assertIn("edge", candidate6.PLANNER["camera"])

    def test_the_frame_from_farther_in_may_be_scored_too(self):
        self.assertNotIn("nearer", candidate7.PLANNER["camera"])
        p = {k: v for k, v in jobs.job("dev150", 1, options=candidate7.OPTIONS, planner=jobs.ALONE).items() if k != "study"}
        self.assertTrue(p["planner"]["nearer"])
        run.scored(p)
        self.assertFalse(verdict.study(dict(options=dict(p["options"], planner=p["planner"]))))

    def test_a_record_of_a_frame_that_nobody_compared_stays_a_study(self):
        for name in ("sight", "nearer"):
            r = dict(request={}, options=dict(sight=True, planner=dict(nearer=True)), metrics={name: {}})
            self.assertTrue(verdict.study(r))
            self.assertFalse(verdict.study(dict(r, metrics={name: {}, "frames": dict(planned=2)})))
            self.assertTrue(verdict.study(dict(r, request=dict(study=True), metrics={name: {}, "frames": dict(planned=2)})))

    def test_not_together_with_edge(self):
        class Program:
            notes = dict(edge=dict(settings={}))
        with self.assertRaises(Exception):
            control.make(Program(), None, None, sight=True)


class Nearer(unittest.TestCase):
    def frames(self, index, **on):
        q = sets.request("once01", index)
        with bodies.using("outboard155"):
            case = dict(controllers.brief(q, bodies.settings("outboard155", "broad")), camera_mount=controllers.MOUNT)
            return case, controllers.picture(case, q["room"], 7, **on)

    def test_the_first_frame_stays_and_says_how_far_in(self):
        case, one = self.frames(87)
        _, two = self.frames(87, nearer=True)
        np.testing.assert_array_equal(one[1], two[1])
        d = nearer.way(case["task"], *one)
        self.assertGreater(d, 0.)
        self.assertLessEqual(d, nearer.MOST)
        self.assertEqual(two[2], nearer.moved(one[0], d))

    def test_the_cup_in_the_sink_shows_from_there_only(self):
        from fable import sight as s
        from robot.depth_pose import Unseen
        case, f = self.frames(87, nearer=True)
        with self.assertRaises(Unseen):
            s.estimate(case["task"], f[0], f[1], sides=True)
        room, _ = s.estimate(case["task"], f[2], f[3], sides=True)
        true = sets.request("once01", 87)["room"]
        self.assertLess(abs(room["x"] + room["drive"] - true["x"] - true["drive"]), .01)


class Lists(unittest.TestCase):
    def test_only_open_requests_and_those_that_round_7_has_run(self):
        ran = {tuple(x) for x in jobs.ran()}
        for name, make in jobs.LISTS.items():
            for p in make():
                self.assertTrue(p["study"], name)
                self.assertTrue(p["set"] in ("dev150", "once01", "once02", "once03") or (p["set"], p["index"]) in ran, (name, p["set"], p["index"]))
                json.dumps(p)


if __name__ == "__main__":
    unittest.main()
