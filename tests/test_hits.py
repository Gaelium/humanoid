"""Switches of the study of 28 December 2026 of what the arm or the hand hits: off by default, each does what it says and leaves the rest alone. Planning alone, no physics."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np

import control
from control import centre, force
from fable import skills_wipe
from plant import attempts
from score import controllers, run, sets
from tests.test_round6 import seen

LOOK = dict(cabinet=True, rears=True, walls=True, tops=True, board=True, mug="either")


def believed(name, index, **more):
    with mock.patch.object(controllers, "_plan", lambda case, room, options, think_s=0.: controllers.Plan(believed=room, info={})):
        plan = seen(name, index, **LOOK, **more)
    return plan.believed, plan.info.get("seen", {})


class Beside(unittest.TestCase):
    """A side return on the camera's side that shows only beside the worktop."""

    def test_a_missed_return_is_found_where_it_stands(self):
        for name, index in (("once03", 11), ("once03", 56), ("once03", 63), ("once02", 138), ("dev150", 88)):
            true = sets.request(name, index)["room"]
            face = .5 * true["aisle"] - .021
            old, _ = believed(name, index)
            new, note = believed(name, index, beside=True)
            sides = [[w for w in d.get("observed_sides", ()) if w["sign"] == -1 and not w.get("partition")] for d in (old, new)]
            self.assertEqual(sides[0], [])
            self.assertTrue(sides[1])
            high = {1.: 1.09, -1.: true["other_return"]}[-1. * true["skirt"]]
            for w in sides[1]:
                self.assertLess(abs(w["inner"] - face), .0025, (name, index))
                self.assertGreaterEqual(w["height"], high)
            self.assertLessEqual(min(w["start"] for w in sides[1]), true["drive"] + true["front"] - .156 + .003)
            self.assertIn("-1", note["beside"])
            self.assertTrue(any(w["sign"] == -1 and w.get("partition") for w in new["observed_sides"]))        # rears goes on behind it

    def test_a_room_without_one_stays_as_it_was(self):
        for index in range(0, 14):
            old, note = believed("dev150", index)
            new, _ = believed("dev150", index, beside=True)
            if sets.request("dev150", index)["cell"] in ("same", "item"):
                self.assertEqual(old, new, index)


class Loft(unittest.TestCase):
    """A level hand on a wiping tool, 6 mm higher."""

    def test_the_higher_one_comes_first_and_the_usual_one_stays(self):
        room = sets.request("once03", 66)["room"]
        origin = np.array([room["x"] + room["drive"], room["y"], room["z"]])
        usual = skills_wipe.sponge_grasps(room, origin, 20.)
        both = skills_wipe.lofted(usual, .006, origin, origin[2] + 1.)
        self.assertEqual([id(g) for g in both if any(g is x for x in usual)], [id(g) for g in usual])
        more = [g for g in both if not any(g is x for x in usual)]
        self.assertEqual(len(more), sum(g.tcp[4] < 1. for g in usual))
        thin = skills_wipe.lofted(usual, .006, origin, origin[2] + .035)        # a block 35 mm high: a level hand 6 mm higher would hold it by 13 mm of its pads
        self.assertEqual([g.family for g in thin if "+" in g.family], [g.family for g in more if g.tcp[4]])
        high = skills_wipe.lofted(usual, .006, origin, origin[2] + .043)
        self.assertEqual({g.family for g in high if g.tcp[4] == 0.}, {"side60+6", "side60", "side64"})
        for g in more:
            after = both[next(n for n, x in enumerate(both) if x is g) + 1]
            np.testing.assert_allclose(g.tcp - after.tcp, [0., 0., .006, 0., 0., 0.], atol=1e-12)
            self.assertNotEqual((g.label, g.family), (after.label, after.family))

    def test_a_brush_is_not_held_by_the_tips_alone(self):
        room = sets.request("once03", 59)["room"]
        origin = np.array([room["x"] + room["drive"], room["y"], room["z"]])
        level = {g.family for g in skills_wipe.lofted(skills_wipe.brush_grasps(room, origin, [np.pi / 2.]), .006, origin) if g.tcp[4] == 0. and "+" in g.family}
        self.assertTrue(level)
        self.assertFalse([name for name in level if name.endswith("x179+6")])

    def test_a_level_hand_goes_higher_and_other_plans_stay(self):
        tools = [(i, seen("once03", i, roomy=True, stroke=True, cabinet=True, rears=True, tops=True, walls=True),
                  seen("once03", i, roomy=True, stroke=True, cabinet=True, rears=True, tops=True, walls=True, loft=True)) for i in (6, 29, 149)]
        for i, a, b in tools:
            if a.prog.notes["grasp"].startswith(("top", "p1.15")):
                self.assertEqual((a.info, a.prog.notes, run.sha(a.prog.recipe())), (b.info, b.prog.notes, run.sha(b.prog.recipe())), i)
            else:
                self.assertIn("+6", b.prog.notes["grasp"])
                self.assertEqual((b.info["loft"]["on"], b.info["loft"]["was"]), (True, a.prog.notes["grasp"]))
                self.assertGreater(b.prog.notes["think_s"], a.prog.notes["think_s"])
        self.assertIn("+6", tools[-1][2].prog.notes["grasp"])
        self.assertNotIn("+6", tools[0][2].prog.notes["grasp"])

    def test_only_wiping_tools_hear_of_it(self):
        a, b = (seen("dev150", 0, roomy=True, **more) for more in ({}, dict(loft=True)))
        self.assertEqual((a.info, a.prog.notes, run.sha(a.prog.recipe())), (b.info, b.prog.notes, run.sha(b.prog.recipe())))


class Box(unittest.TestCase):
    def test_the_carton_keeps_its_squeeze_unless_asked(self):
        for box, want in ((None, 12.), (20., 20.), (5., 12.)):
            prog = SimpleNamespace(effort=12., notes={})
            note = force.tighten(prog, dict(item="handoff"), box=box)
            self.assertEqual((prog.effort, note["on"]), (want, want > 12.))


class Share(unittest.TestCase):
    """The hand that takes the carton over gives way while its jaws close."""

    @classmethod
    def setUpClass(cls):
        cls.prog = seen("dev150", 25).prog
        cls.robot = attempts.Robot(dict(cls.prog.c, mode="E"), cls.prog)

    def play(self, newton, jaw=lambda left: .080, **settings):
        """Trims of both hands and the log, while the joints of hand b read a push of so many N along its closing direction, only in "Share"."""
        ctl = control.make(self.prog, self.robot.spec, self.robot.kin, centre=dict(settings) or True)
        r, part = self.robot.connect(), ctl.parts[0]
        names = {s.name: s for s in self.prog.segments}
        ctl.k = round(names["Receive"].t0 / ctl.step_s)
        at = {k: self.prog.at(names["Share"].t0)[1][i] for i, k in enumerate("ab")}
        side = ctl.kin["b"].fk(at["b"])[1][:, 1]
        push = np.linalg.pinv(part.aim("b", at["b"])) @ (newton * side)
        while True:
            on = ctl.k > round(names["Share"].t0 / ctl.step_s)
            r = replace(r, t=r.t + .005, q=at, load=dict(a=np.zeros(6), b=push if on else np.zeros(6)), jaw=dict(r.jaw, b=jaw(names["Share"].t1 - ctl.k * ctl.step_s) if on else .1))
            if ctl.step(r).phase not in ("Receive", "Share"):
                return ctl, side

    def test_off_nothing_changes(self):
        self.assertEqual(centre.Settings().share, 0.)
        ctl, _ = self.play(8.)
        self.assertEqual((ctl.log["centre"]["on"], ctl.log["centre"]["why"]), (False, "one hand"))
        self.assertFalse(ctl.trim["a"].any() or ctl.trim["b"].any())

    def test_a_clear_push_moves_the_second_hand_alone_and_level(self):
        for newton, sign in ((8., 1.), (-8., -1.), (3., 0.)):
            ctl, side = self.play(newton, share=.03)
            self.assertFalse(ctl.trim["a"].any())
            np.testing.assert_allclose(ctl.trim["b"][:3], sign * .022 * side * (1., 1., 0.) / (side[:2] @ side[:2]), atol=1e-6)

    def test_it_stands_still_once_the_jaws_are_as_far_closed_as_the_carton_is_wide(self):
        n, dims = self.prog.notes, self.prog.scene["dims"]
        wide = dims[0 if (n["pick_turn"] + n["rel"]) % 2 else 1]
        free, _ = self.play(8., share=.01)
        held, _ = self.play(8., jaw=lambda left: wide + (.0005 if left < 1. else .030), share=.01)
        self.assertLess(held.log["centre"]["moved_mm"]["b"], free.log["centre"]["moved_mm"]["b"] - 5.)
        self.assertAlmostEqual(held.log["centre"]["held_mm"], 1e3 * wide + .5, delta=.1)


if __name__ == "__main__":
    unittest.main()
