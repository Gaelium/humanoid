"""Study 17: the option sight, off by default and never in a score. The tests of the hand in a made-up picture are those of study 7 (3d31609)."""
import json
import unittest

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


class Off(unittest.TestCase):
    def test_no_candidate_has_it_and_no_score_may(self):
        for options in (candidate.OPTIONS, candidate7.OPTIONS):
            self.assertNotIn("sight", options)
        self.assertIn("sight", verdict.STUDY)
        p = dict(jobs.job("dev150", 1))
        run.scored(p)
        with self.assertRaises(ValueError):
            run.scored({k: v for k, v in p.items() if k != "study"})

    def test_only_edge_is_missing_from_the_planner(self):
        self.assertEqual(dict(jobs.PLANNER, edge=True), candidate7.PLANNER["camera"])
        self.assertIn("edge", candidate6.PLANNER["camera"])

    def test_the_frame_from_farther_in_is_a_study_too(self):
        self.assertNotIn("nearer", candidate7.PLANNER["camera"])
        p = dict(jobs.job("dev150", 1, options=candidate7.OPTIONS, planner=jobs.ALONE))
        run.scored(p)
        with self.assertRaises(ValueError):
            run.scored({k: v for k, v in p.items() if k != "study"})
        self.assertTrue(verdict.study(dict(options=dict(planner=dict(nearer=True)))))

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
