"""Package 3: feeling for the edge of the supporting surface, and rating plans by the offsets that they stand."""
from dataclasses import replace
from types import SimpleNamespace
import unittest

import numpy as np

import control
from control import ample, edge, feel
from fable.world import World
from plant import attempts
from rig import play
from score import controllers, sets


def planned(name, index, **planner):
    case = sets.request(name, index)
    return case, controllers.known(controllers.brief(case, {}), case["room"], **planner)


class Rated(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case, cls.usual = planned("homesone", 5)
        cls.same, cls.rated = planned("homesone", 5, ample=dict(choose=False))

    def test_rating_changes_no_goal_of_the_program(self):
        a, b = self.usual.prog, self.rated.prog
        self.assertNotIn("risk", a.notes)
        self.assertEqual([(s.name, s.t0, s.t1) for s in a.segments], [(s.name, s.t0, s.t1) for s in b.segments])
        for x, y in zip(a.segments, b.segments):
            np.testing.assert_array_equal(x.q1, y.q1)
        self.assertGreater(b.notes["think_s"], 0.)              # and it is paid for

    def test_a_larger_offset_never_risks_less_than_none(self):
        s = ample.Shifted(controllers.brief(self.case, {}), self.case["room"])
        ways = s.ways(self.rated.prog)
        self.assertIsNone(s.hits(self.rated.prog, ways, (0., 0., 0.)))
        self.assertIsNotNone(s.hits(self.rated.prog, ways, (0., .05, 0.)))      # a jaw stands in the mug
        left = self.rated.prog.notes["risk"]
        self.assertEqual(set(left), {"", "z", "x", "y"})
        self.assertTrue(all(0. <= v <= 1. for v in left.values()))

    def test_only_goals_without_a_heading_are_turned(self):
        for index, free in ((15, False), (99, True)):           # a cup and a round article for a shelf
            case = sets.request("dev150", index)
            c = ample.Choice(controllers.brief(case, {}), case["room"])
            turns = {round(x[-1], 6) for x in c.poses(0., 12)}
            self.assertEqual(len(turns) > 1, free, turns)

    def test_measuring_must_be_worth_its_time(self):
        s = edge.Settings(worth=150.)
        self.assertEqual(edge.worth({"": 0., "z": 0., "x": 0., "y": 0.}, s, "xy"), "")
        self.assertEqual(edge.worth({"": .8, "z": .8, "x": 1., "y": .5}, s, "xy"), "xy")
        self.assertEqual(edge.worth({"": .5, "z": .5, "x": 1., "y": 0.}, s, "xy"), "y")
        self.assertEqual(edge.worth({"": .5, "z": 0., "x": 0., "y": 0.}, s, "xy"), "z")
        self.assertEqual(edge.worth({"": .5, "z": .5, "x": .5, "y": 0.}, s, "x"), "")        # there is no edge across y
        self.assertEqual(edge.worth({"": 0., "z": 0., "x": 0., "y": 0.}, replace(s, worth=0.), "xy"), "xy")


class Table:
    """A surface somewhere else than believed, and ``drop`` lower towards its ends. The hand goes where it is sent."""

    def __init__(self, prog, shift, z, drop=0.):
        d = prog.c["room"]
        near, half = d["drive"] + d["front"], min(.66, .5 * d["aisle"] - .03)
        self.low, self.high = np.array([near, -half]) + shift, np.array([d["drive"] + d["wall"], half]) + shift
        self.top, self.gap, self.drop = d["z"] + z, prog.gap, drop

    def touched(self, kin, c, tag):
        p, R = kin[tag].fk(c.q[tag], c.base[0])
        tips = np.array([p + R @ (feel.TIP[0][0], .5 * a * self.gap, b * feel.TIP[0][2]) for a in (-1, 1) for b in np.linspace(-1, 1, 65)])
        inside = ((tips[:, :2] > self.low) & (tips[:, :2] < self.high)).all(axis=1)
        return bool((inside & (tips[:, 2] < self.top - self.drop * (np.abs(tips[:, 1]) > .4))).any()), float(tips[:, 2].min())


class Felt(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case, cls.plan = planned("homesone", 5, ample=dict(choose=False), edge=dict(worth=0.))

    def play(self, shift, z, drop=0.):
        prog = self.plan.prog
        robot = attempts.Robot(prog.c, prog)
        ctl = control.make(prog, robot.spec, robot.kin)
        ctl.k = round(next(s.t0 for s in ctl.prog.segments if s.name == "Reach") / .005) - 2
        ctl.parts = [p for p in ctl.parts if isinstance(p, edge.Edge)]
        table, r, way = Table(prog, shift, z, drop), robot.connect(), []
        while True:
            c = ctl.step(r)
            if c.phase == "Reach":
                return ctl, robot, way
            hit, low = table.touched(robot.kin, c, "a")
            way.append((c.phase, {k: np.array(q) for k, q in c.q.items()}, hit, low))
            r = replace(r, t=r.t + .005, fresh=True, q={k: np.array(q) for k, q in c.q.items()}, wrist_N={"a": 5. * hit, "b": 0.})

    def test_it_finds_the_offset_by_going_straight_down(self):
        for shift, z in (((0., 0.), 0.), ((.007, -.0071), .006), ((-.010, .003), -.006), ((.004, .0149), .0085)):
            ctl, robot, way = self.play(np.array(shift), z)
            log = ctl.log["edge"]
            self.assertEqual(log["want"], "xy")
            self.assertEqual(self.plan.info["edge"]["places"], ["ax", "ay"])
            np.testing.assert_allclose(ctl.trim["a"][:3], [*shift, z], atol=edge.Settings().fine + 1e-4)
            self.assertLess(abs(ctl.trim["a"][2] - z), 1e-4)
            self.assertLessEqual(log["extra_s"], robot.allowed["edge"])
            for (p, q, hit, _), (_, last, _, _) in zip(way[1:], way):
                if hit:                                         # it meets the surface only in the slow descent, or while it leaves it
                    self.assertTrue(p in ("+feel edge", "+Edge"))
                if p == "+feel edge":
                    np.testing.assert_allclose(q["a"][1:], last["a"][1:], atol=1e-9)
                    self.assertLessEqual(abs(q["a"][0] - last["a"][0]), .005 * feel.Settings().speed + 1e-9)
            jump = max(np.abs(q["a"] - last["a"]).max() for (_, q, _, _), (_, last, _, _) in zip(way[1:], way))
            self.assertLess(jump, .02)
            self.assertTrue(all(np.array_equal(q["b"], way[0][1]["b"]) for _, q, _, _ in way))

    def test_the_second_edge_may_lie_at_another_height(self):
        for y in (-.012, .0, .009):
            ctl, robot, _ = self.play(np.array([.004, y]), .003, .002)
            np.testing.assert_allclose(ctl.trim["a"][:3], [.004, y, .003], atol=edge.Settings().fine + 1e-4)
            self.assertLessEqual(ctl.log["edge"]["extra_s"], robot.allowed["edge"])

    def test_nothing_there_leaves_the_plan_as_it_is(self):
        ctl, _, _ = self.play(np.zeros(2), -.05)
        self.assertIsNone(ctl.log["edge"]["z_mm"])
        self.assertFalse(ctl.trim["a"].any())

    def test_where_the_arm_cannot_make_the_correction_it_fades(self):
        prog = self.plan.prog
        spans = {s.name: (s.t0, s.t1) for s in prog.segments}
        way = spans["Transfer"]
        bad = [prog.at(round(float(t), 7))[1][0] for t in np.arange(spans["Reach"][0], prog.segments[-1].t1, .1) if abs(t - np.mean(way)) < .15]
        self.assertTrue(bad)

        class Short:                                            # out of reach for a moment on the way to the goal
            def nudge(self, q, d):
                return q + 1e-3, not (d[:2].any() and any(np.array_equal(q, x) for x in bad))
        ctl = SimpleNamespace(prog=prog, kin={"a": Short()}, step_s=.005, ticks=round(prog.segments[-1].t1 / .005), k=0, trim={"a": np.zeros(4)})
        part = SimpleNamespace(ctl=ctl, goal=np.array([.009, -.006, .005, 0.]), at=next(s for s in prog.segments if s.name == "Reach"))
        t, xy, z = edge.Edge.fit(part, "a").T
        self.assertTrue((z == 1.).all())
        self.assertEqual((xy.min(), xy[0], xy[-1]), (0., 1., 1.))
        self.assertLessEqual(np.abs(np.diff(xy)).max() * np.hypot(.009, .006) / .1, edge.BEND + 1e-9)
        held = lambda x: np.concatenate([x[(t > spans[n][0]) & (t < spans[n][1])] for n in ("Grip", "Release")])
        self.assertEqual(np.ptp(held(xy)), 0.)
        bad[:] = [prog.at(round(float(x), 7))[1][0] for x in t if abs(x - np.mean(spans["Grip"])) < .15]
        t, xy, _ = edge.Edge.fit(part, "a").T                   # too short at the grasp: the same at the goal, and the article comes down right
        self.assertEqual((held(xy).min(), held(xy).max()), (0., 0.))

    def test_off_by_default_and_says_why_when_it_does_nothing(self):
        _, plan = planned("homesone", 5)
        robot = attempts.Robot(plan.prog.c, plan.prog)
        self.assertNotIn("edge", robot.allowed)
        self.assertIs(type(control.make(plan.prog, robot.spec, robot.kin)), play.HookPlayer)
        self.assertEqual(edge.plan(plan.prog)["why"], "nobody said how much the plan stands")
        self.assertNotIn("edge", plan.prog.notes)

    def test_beside_a_side_panel_only_the_front_edge_and_the_draining_board_count(self):
        room, rack = (sets.request("homesone", i)["room"] for i in (6, 54))
        self.assertTrue(room["skirt"] and rack["skirt"] and rack["item"] == "rack")
        axes = [sorted(x[0] for x in edge.edges(World(dict(self.plan.prog.c, room=r), .01))) for r in (room, rack)]
        self.assertEqual(axes, [[0], [0, 0, 1, 1]])


if __name__ == "__main__":
    unittest.main()
