"""Round 6 of package 3, the camera's failures: every switch is off by default, does what it says and leaves the rest alone. Planning alone, no physics."""
import json
from types import SimpleNamespace
import unittest

import numpy as np

from control import force
from fable import skills, skills_bimanual
from plant import candidate, round6
from score import conditions, controllers, run, sets


def seen(name, index, **planner):
    """What the camera controller plans on a development request, with the frame of its scored run."""
    case = sets.request(name, index)
    brief = dict(controllers.brief(case, {}), camera_mount=controllers.MOUNT)
    return controllers.camera(brief, *controllers.picture(brief, case["room"], conditions.hidden(sets.salt(name), case, "camera")), **planner)


class Force(unittest.TestCase):
    def test_every_kind_gets_its_squeeze_and_never_less_than_before(self):
        want = dict(cup=22., mug=22., shelf=22., sink=22., rack=22., bowl=11., plate=11., bin=16.)
        self.assertEqual({k for k in want if want[k] == skills.squeeze(dict(dims=[.08, .08, .1, 9.], mu=.1), 9.)}, set(force.ROUND))      # the most that the usual rule asks for
        for item in ("spoon", "block", "drawer", "cupboard", "handoff", "scrubber", "palmbrush", *want):
            for was in (5., 9., 20., 30.):
                prog = SimpleNamespace(effort=was, notes={})
                note = force.tighten(prog, dict(item=item))
                self.assertEqual(prog.effort, max(was, want.get(item, 0.)), (item, was))
                self.assertEqual(note["on"], prog.effort > was)
        for wrong in (0., 22.5):
            with self.assertRaises(ValueError):
                force.tighten(SimpleNamespace(effort=9., notes={}), dict(item="cup"), round=wrong)

    def test_the_way_stays_and_the_landing_of_a_dish_eases_from_the_new_squeeze(self):
        for index in (0, 5):                                                # a cup, and the first dish of dev150
            index = next(i for i in range(index, 150) if sets.request("dev150", i)["task"] in (("cup",), ("plate", "bowl"))[index > 0] and sets.request("dev150", i)["cell"] == "same")
            usual, firm = (seen("dev150", index, **more) for more in ({}, dict(force=True)))
            self.assertEqual(run.sha(usual.prog.recipe()), run.sha(firm.prog.recipe()))
            self.assertEqual(usual.prog.path.t, firm.prog.path.t)
            self.assertNotIn("force", usual.info)
            self.assertEqual(firm.info["force"], dict(on=True, was=usual.prog.effort, now=firm.prog.effort))
            self.assertEqual(firm.info["seen"]["assumes"], [controllers.ASSUMES["force"]])
            hook = getattr(firm.prog, "feedback", None)
            self.assertEqual(type(hook) is skills_bimanual.Landing, index > 0 and firm.prog.effort == 11.)
            if hook:
                self.assertEqual((hook.hold, hook.grip, firm.prog.notes["force"], usual.prog.feedback.hold), (11., 11., 11., usual.prog.effort))
                hook.reset()
                self.assertEqual(hook.grip, 11.)
            else:
                self.assertEqual(firm.prog.effort, 22.)

    def test_who_knows_weight_and_friction_has_no_such_switch(self):
        case = sets.request("dev150", 0)
        for item in ("cup", "bowl"):                                        # two hands have a setting of that name, in N
            with self.assertRaises(ValueError):
                controllers.known(controllers.brief(case, {}), dict(case["room"], item=item), force=True)


class Draws(unittest.TestCase):
    def test_nobody_used_them_and_no_two_steps_share_one(self):
        gone, before = {(n, i) for n, x in json.loads(round6.USED.read_text()).items() for i in x}, set()
        for step, (switch, wanted, acts) in round6.STEPS.items():
            mine = round6.drawn(step)
            self.assertEqual(mine, round6.drawn(step))
            self.assertEqual(len(mine), sum(len(tasks) * count for tasks, count, _ in wanted))
            self.assertFalse(set(mine) & (gone | before | set(round6.ELSEWHERE)))
            before |= set(mine)
            self.assertIn(step, round6.EXPECTED)
            for tasks, _, cells in wanted:
                self.assertLessEqual(set(tasks), set(acts))

    def test_both_sides_differ_in_the_step_alone(self):
        for step, (switch, *_) in round6.STEPS.items():
            a, b = (list(round6.jobs(step, s)) for s in ("before", "after"))
            for x, y in zip(a, b):
                self.assertEqual(y, dict(x, planner=dict(x["planner"], **switch)))
                self.assertNotEqual(x, y)
        self.assertEqual(round6.planner(()), candidate.PLANNER["camera"])


if __name__ == "__main__":
    unittest.main()
