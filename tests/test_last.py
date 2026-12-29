"""The planners that are asked last (control/upward.py, handle.py, ride.py) and the second reading of a frame (control/see.py, again): off by default, and without a say where a plan exists.
Planning alone, no physics."""
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np

from control import both, handle, see, upward
from fable import skills
from rig.planner import accelerate
from robot import home_room
from score import conditions, controllers, run, sets

ALL = dict(upward=True, handle=True, ride=True, both=True, reread=True)


def frame(name, index):
    case = sets.request(name, index)
    brief = dict(controllers.brief(case, {}), camera_mount=controllers.MOUNT)
    return case, brief, controllers.picture(brief, case["room"], conditions.hidden(sets.salt(name), case, "camera"))


def believed(name, index):
    """The estimate from the frame, before anything is planned, and the frame itself."""
    case, brief, shot = frame(name, index)
    with mock.patch.object(controllers, "_plan", lambda case, room, *a, **k: controllers.Plan(refusal="stop", believed=room)):
        return case, brief, controllers.camera(brief, *shot, cabinet=True, rears=True, tops=True, board=True, walls=True).believed, [shot[:2]]


class Last(unittest.TestCase):
    def test_a_plan_that_exists_stays_as_it_is(self):
        for index in (0, 4):                                    # a cup and a spoon, both with a plan
            case, brief, shot = frame("dev150", index)
            usual, more = (controllers.camera(brief, *shot, roomy=True, **on) for on in ({}, ALL))
            self.assertEqual((usual.refusal, more.refusal), (None, None))
            self.assertEqual(run.sha(usual.prog.recipe()), run.sha(more.prog.recipe()))
            self.assertEqual({*more.info} - {*usual.info}, {"seen"})
            self.assertEqual(more.info["seen"]["assumes"], [controllers.ASSUMES[k] for k in ("reread", "handle")])

    def test_they_are_asked_one_after_the_other_and_share_the_time(self):
        asked, found = [], SimpleNamespace(notes={})

        def one(name, found):
            def plan(case, room, prepare=None, left=0., **options):
                asked.append((name, round(left)))
                return found, dict(think_s=30.)
            return plan
        with mock.patch("control.upward.plan", one("upward", None)), mock.patch("control.handle.plan", one("handle", found)), mock.patch("control.ride.plan", one("ride", None)):
            info = {}
            self.assertEqual(controllers._last({}, {}, True, ALL, {}, 100., info), (found, 60.))
            self.assertEqual(found.notes, dict(last="handle"))
            self.assertEqual((asked, sorted(info)), ([("upward", 100), ("handle", 70)], ["handle", "upward"]))
            asked.clear()
            self.assertEqual(controllers._last({}, {}, True, ALL, {}, 33., {}), (None, 30.))
            self.assertEqual(asked, [("upward", 33)])
            asked.clear()
            self.assertEqual(controllers._last({}, {}, True, {}, {}, 100., {}), (None, 0.))
            self.assertEqual(asked, [])

    def test_each_has_its_articles(self):
        self.assertIsNone(upward.plan({}, dict(item="spoon"))[0])
        self.assertIsNone(upward.plan({}, dict(item="bowl"))[0])
        self.assertIsNone(handle.plan({}, dict(item="cup"))[0])
        self.assertIsNone(both.plan({}, dict(item="cup"))[0])


class Reread(unittest.TestCase):
    def test_a_canister_is_no_jar(self):
        """once03 24: robot/depth_pose.py took the canister that stands nearer, 136 mm from the jar."""
        case, brief, d, frames = believed("once03", 24)
        true = case["room"]
        off = lambda d: 1e3 * np.hypot(d["x"] + d["drive"] - true["x"] - true["drive"], d["y"] - true["y"])
        other, note = see.again(d, frames)
        self.assertGreater(off(d), 100.)
        self.assertLess(off(other), 8.)
        self.assertAlmostEqual(note["opening_mm"], 1e3 * true["headroom"], delta=4.)
        self.assertLessEqual(note["opening_mm"], 1e3 * true["headroom"])

    def test_a_guessed_cabinet_becomes_steps_and_hides_nothing(self):
        case, brief, d, frames = believed("dev150", 79)
        other, note = see.again(d, frames)
        steps = np.array(other["steps"])
        self.assertTrue(np.allclose(steps[1:, 0], steps[:-1, 1]))               # no gap between them
        self.assertTrue((np.diff(steps[:, 2]) <= 1e-9).all())                   # and lower towards the wall
        self.assertAlmostEqual(steps[-1, 1], d["wall"] + d["drive"], places=6)
        self.assertGreaterEqual(steps[-1, 2], d["z"] + d["under"] - .005)       # nowhere lower than the one box, but for the finer depths
        self.assertEqual({k: v for k, v in other.items() if k != "steps"}, d)
        names = [{n for n in home_room.room(room).split('"') if n.startswith("upper_unit")} for room in (d, other)]
        self.assertEqual((names[0], len(names[1])), ({"upper_unit"}, len(steps)))

    def test_the_second_reading_takes_its_time(self):
        """Booked before the planners of LAST are asked, also where it finds nothing new, and never without the switch."""
        case, brief, shot = frame("once03", 24)
        for other in (None, dict(item="shelf", drive=0.)):
            asked = []

            def plan(case, room, options, think=0., usual=True):
                asked.append(think)
                return controllers.Plan(refusal="no_path", believed=room, spent=think + 5.)
            with mock.patch.object(controllers, "_plan", plan), mock.patch.object(see, "again", lambda *a: (other, {})):
                found = controllers.camera(brief, *shot, reread=True, upward=True)
                self.assertNotIn("reread", controllers.camera(brief, *shot).info)
            self.assertEqual(found.info["reread"]["think_s"], see.AGAIN)
            self.assertTrue(np.allclose(asked, [0., 5. + see.AGAIN, 0.] if other else [0., 0.]))
            self.assertTrue(other or found.spent == 5. + see.AGAIN)

    def test_a_cabinet_that_was_seen_is_not_guessed_again(self):
        case, brief, d, frames = believed("dev150", 79)
        self.assertIsNone(see.again(dict(d, overhang=0.), frames)[0])
        self.assertIsNone(see.again(dict(d, overhang=.30), frames)[0])


class Both(unittest.TestCase):
    def test_a_plate_in_an_alcove(self):
        """dev150 138: the usual list has no plan, not even in the exact room. The stop lies between the usual ones, the grips between the usual headings, and the goal stays."""
        case = sets.request("dev150", 138)
        brief = controllers.brief(case, {})
        self.assertIsNone(skills.make(brief, case["room"]).plan())
        prog, note = both.plan(brief, case["room"], accelerate, 60.)
        self.assertTrue(prog.check["feasible"])
        self.assertEqual(note["first_mm"], 0.)
        self.assertGreaterEqual(note["apart_deg"], 150)
        self.assertLess(note["think_s"], 60.)


class End(unittest.TestCase):
    def test_a_spoon_by_the_end_of_its_handle(self):
        """dev150 79: nothing else has a plan. The end place lies near the goal, and the last millimetres go down steeply."""
        case, brief, d, frames = believed("dev150", 79)
        prog, note = handle.plan(brief, see.again(d, frames)[0], accelerate, 100.)
        self.assertTrue(prog.check["feasible"])
        self.assertLess(note["first_mm"], 25.)
        self.assertLess(note["think_s"], 100.)
        s = next(s for s in prog.segments if s.name == "Place")
        a, b, _ = next(iter(s.cart.values()))
        self.assertLess(np.hypot(*(b[:2] - a[:2])), .010)
        self.assertGreater(a[2] - b[2], .003)


if __name__ == "__main__":
    unittest.main()
