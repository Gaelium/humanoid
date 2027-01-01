"""Round 7 of package 3: what the merge of its four studies has to take care of, and that every new switch says what it takes for true. Planning alone, no physics."""
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np

import control
from control import centre, feel, force, gentle
from score import controllers, run, sets
from tests.test_round6 import seen


class Merged(unittest.TestCase):
    def test_a_second_reading_of_the_frame_asks_no_usual_planner_again(self):
        """dry and loft plan twice with the usual planners. After a refusal the frame is read once more for the last planners alone."""
        for index, item in ((14, "palmbrush"), (6, "scrubber")):
            case = sets.request("dev150", index)
            self.assertEqual(case["task"], item)
            asked = mock.Mock(side_effect=AssertionError("the usual planners were asked"))
            with mock.patch("control.roomy.plan", asked), mock.patch("control.wide.plan", asked), mock.patch.object(controllers, "_dry", asked), mock.patch.object(controllers, "_loft", asked):
                plan = controllers._plan(controllers.brief(case, {}), case["room"], dict(roomy=True, dry=True, loft=True, upward=True, both=True), 3., usual=False)
            self.assertEqual((plan.refusal, plan.spent), ("no_path", 3.))

    def test_a_dish_that_only_both_plans_keeps_its_squeeze(self):
        for last, want in ((None, 22.), ("handle", 22.), ("both", 11.)):
            prog = SimpleNamespace(effort=5., notes=dict(holds="+0.10/135", **({"last": last} if last else {})))
            self.assertEqual((force.tighten(prog, dict(item="plate"), near=22.)["now"], prog.effort), (want, want), last)
        prog = SimpleNamespace(effort=5., notes=dict(holds="+0.10/180"))         # these hands face each other
        self.assertEqual(force.tighten(prog, dict(item="plate"), near=22.)["now"], 11.)

    def test_the_last_planner_that_found_the_plan_is_named(self):
        found = SimpleNamespace(notes={})
        with mock.patch("control.both.plan", lambda *a, **k: (found, dict(think_s=2.))):
            self.assertEqual(controllers._last({}, {}, True, dict(both=True), {}, 100., {}), (found, 2.))
        self.assertEqual(found.notes, dict(last="both"))

    def test_the_carton_and_the_dish_have_one_signature(self):
        for item, more, want in (("handoff", dict(box=20.), 20.), ("handoff", dict(near=22.), 12.), ("bowl", dict(near=22., box=20.), 22.), ("bin", dict(near=22., box=20.), 16.), ("cup", dict(near=20., box=20.), 22.)):
            prog = SimpleNamespace(effort=12. if item == "handoff" else 5., notes=dict(holds="+0.10/158"))
            force.tighten(prog, dict(item=item), **more)
            self.assertEqual(prog.effort, want, item)


class Thought(unittest.TestCase):
    """A higher hold that is asked for in vain costs all of its questions."""

    def play(self, what, item, high):
        usual = controllers.Plan(SimpleNamespace(notes=dict(think_s=10., arm="a", grasp="side60/+0.00"), arms=dict(a=None), segments=[SimpleNamespace(name="Grip", grip="a", q0=[None], base0=0.)]), info=dict(roomy={}))
        answers = iter((usual, high))
        with mock.patch.object(controllers, "_plan", lambda *a, **k: next(answers)), mock.patch("control.feel.clearance", lambda *a: (0., None)), mock.patch("fable.kin.forward", lambda *a: np.zeros(6)):
            return getattr(controllers, what)({}, dict(item=item, dims=[.05, .05, .2, .2]), {}, 0.)

    def test_every_question_of_a_search_in_vain_is_thought(self):
        for what, item in (("_dry", "palmbrush"), ("_loft", "scrubber")):
            out = self.play(what, item, controllers.Plan(refusal="no_path", info=dict(roomy=dict(think_s=4.), checks=9, fast="c"), spent=31.5))      # the longer wipe and three roomy questions
            self.assertEqual((out.prog.notes["think_s"], out.info[what[1:]]["on"], out.info[what[1:]]["think_s"]), (31.5, False, 21.5))
            from control.core import search_s
            out = self.play(what, item, controllers.Plan(refusal="no_path", info=dict(checks=4000, fast="c"), spent=10.))                                   # without roomy
            self.assertEqual(out.prog.notes["think_s"], round(10. + search_s(4000, "c", item), 2))

    def test_a_brush_that_no_higher_hold_fits(self):
        """homesfive 299, public and named by the judge of the studies: nothing higher plans, and the way is the usual one. Until the merge only the last of the questions was charged."""
        on = dict(cabinet=True, rears=True, tops=True, board=True, walls=True, roomy=True, stroke=True)
        a, b = (seen("homesfive", 299, **on, **more) for more in ({}, dict(dry=True)))
        self.assertEqual((run.sha(a.prog.recipe()), b.info["dry"]["on"]), (run.sha(b.prog.recipe()), False))
        self.assertAlmostEqual(b.prog.notes["think_s"], a.prog.notes["think_s"] + b.info["dry"]["think_s"], places=2)
        self.assertGreater(b.info["dry"]["think_s"], 2 * a.info["stroke"]["think_s"] / 3)


class Said(unittest.TestCase):
    ON = dict(options=dict(feel=dict(beside=.015, net=1., far=True, over=True), centre=dict(share=.03, rest=.01), gentle=dict(stand=8., fade=.6, follow=.001, level=.016, firm=.3, edge=.3, middle=.01), wipe=True, sight=dict(second=True, sent=True),
                           planner=dict(tops=True, edge=True, force=dict(near=22., box=20.), stroke=True, pace=dict(mug=dict(Enter=2.)), dry=True, deeper=True, loft=True, beside=True, reread=True, nearer=True, upward=True,
                                        handle=True, both=True, lower=True)))

    def test_every_new_switch_says_what_it_takes_for_true_or_that_it_takes_nothing(self):
        import inspect
        import re
        new = {*re.findall(r'options\.pop\("(\w+)"', inspect.getsource(controllers._plan)), *controllers.LAST, *inspect.signature(controllers.camera).parameters}
        old = {"case", "calibration", "image", "other", "options", "fast", "roomy", "wide", "ample", "land", "unfold", "mug", "cabinet", "rears", "walls", "board", "second"}        # from before round 7, and without a sentence
        self.assertEqual(new - old - {*controllers.ASSUMES} - {*controllers.NOTHING}, set())
        self.assertEqual({*controllers.ASSUMES} & {*controllers.NOTHING}, set())
        for part, settings in ((feel, {"far", "over"}), (centre, {"share", "rest"}), (gentle, {"stand", "level", "firm"})):
            self.assertLessEqual(settings, {*part.Settings.__dataclass_fields__})
            self.assertFalse(any(getattr(part.Settings(), x) for x in settings), "off by default")
            self.assertLessEqual(settings, {*controllers.ASSUMES} | {*controllers.NOTHING})
        self.assertNotIn("cores", new)

    def test_the_sentences_belong_to_what_is_on_and_to_who_does_not_know(self):
        every = [*controllers.ASSUMES.values()]
        self.assertEqual(controllers.assumes(self.ON["options"], "camera"), every)
        told = [x for k, x in controllers.ASSUMES.items() if k not in controllers.SEEN]
        self.assertEqual(controllers.assumes(self.ON["options"], "known"), told)
        for options in ({}, dict(planner=None), dict(feel=True, centre=True, gentle=True), dict(planner=dict(wide=dict(near=True))), dict(feel=dict(over=True), planner=dict(pace=dict(mug=dict(Enter=2.))))):
            self.assertEqual(controllers.assumes(options, "camera"), [], options)
        self.assertEqual(controllers.assumes(dict(planner=dict(force=dict(box=20.))), "camera"), [controllers.ASSUMES[k] for k in ("force", "box")])


if __name__ == "__main__":
    unittest.main()
