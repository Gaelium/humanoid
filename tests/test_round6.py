"""Round 6 of package 3, the camera's failures: every switch is off by default, does what it says and leaves the rest alone. Planning alone, no physics."""
import json
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np

from control import core, edge, force, see, unfold, wide
from fable import kin, skills, skills_bimanual
from fable.world import World, settings
from plant import candidate, candidate6, round6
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
                self.assertEqual((hook.hold, hook.usual, firm.prog.notes["force"], usual.prog.feedback.hold, usual.prog.feedback.usual), (11., usual.prog.effort, 11., usual.prog.effort, None))
                at, mon, squeeze = {s.name: s.t0 for s in reversed(firm.prog.segments)}, SimpleNamespace(forces=np.zeros((2, 6))), {}
                for prog in (firm.prog, usual.prog):
                    squeeze[prog] = {}
                    for t in np.arange(0., prog.duration, .005):
                        prog.feedback(t, "", np.zeros((2, 6)), SimpleNamespace(delay=0), mon)
                        squeeze[prog][round(t, 3)] = prog.effort
                for t, now in squeeze[firm.prog].items():
                    was = squeeze[usual.prog][t]
                    if at["Lift"] + hook.FIRM < t < at["Tare"]:
                        self.assertEqual(now, 11.)
                    elif t <= at["Lift"] or t >= at["Place"]:           # it stands on something, or will soon
                        self.assertAlmostEqual(now, was, delta=1e-9, msg=t)
                    self.assertGreaterEqual(now, was - 1e-9)
            else:
                self.assertEqual(firm.prog.effort, 22.)

    def test_who_knows_weight_and_friction_has_no_such_switch(self):
        case = sets.request("dev150", 0)
        for item in ("cup", "bowl"):                                        # two hands have a setting of that name, in N
            with self.assertRaises(ValueError):
                controllers.known(controllers.brief(case, {}), dict(case["room"], item=item), force=True)


class Unfolding(unittest.TestCase):
    """once01 116, a bin beside a side counter that counts as high: folded at the stop the arms find no way out, and a canister stands beside the hands' way in."""

    def test_the_drive_in_keeps_its_distance_by_the_uncompiled_measure_too(self):
        plan = seen("once01", 116, unfold=True)
        self.assertIsNone(plan.refusal)
        self.assertEqual((plan.info["fast"], plan.info["unfold"]["on"], plan.info["unfold"]["higher"]), ("c: two hands", True, 1))
        prog, names = plan.prog, [s.name for s in plan.prog.segments]
        self.assertEqual(names[:names.index("Grip")], ["Stand by", "Approach", *["Reach"] * names.count("Reach"), "Advance", "Park", "Descend", "Enter"])
        drive = prog.segments[names.index("Advance")]
        self.assertAlmostEqual(1000. * (drive.base1 - drive.base0), prog.notes["drive_in_mm"], delta=.06)
        case = controllers.brief(sets.request("once01", 116), {})
        skill = skills_bimanual.make(case, plan.believed)
        self.assertIs(type(skill.w), skills_bimanual.ExactWorld)
        p, w = skill.p, skill.w
        cans = [i for i, n in enumerate(w.names) if n.startswith("neighbor")]
        self.assertTrue(cans)
        at = w.m.geom_pos[cans].copy()

        def least(segment):
            out = 1.
            for u in np.linspace(0., 1., 25):
                base = segment.base0 + u * (segment.base1 - segment.base0)
                c, pair, fixed = p.clearance(skills_bimanual.Context(base=base, gaps=(prog.gap, prog.gap)), segment.joints(u, prog.arms, base))
                self.assertTrue(fixed, (segment.name, u, pair))
                out = min(out, c)
            return out

        for s in prog.segments[:names.index("Enter")]:
            self.assertGreaterEqual(least(s), skills_bimanual.FLOOR - 1e-4, s.name)
        for y in (unfold.ASIDE, -unfold.ASIDE):                 # nearer on either side
            w.m.geom_pos[cans] = at + (0., y, 0.)
            self.assertGreater(least(drive), 0.)
        w.m.geom_pos[cans] = at

    def test_what_plans_at_the_stop_stays_and_thinks_less(self):
        index = next(i for i in range(150) if sets.request("dev150", i)["task"] == "bowl" and sets.request("dev150", i)["cell"] == "same")
        a, b = (seen("dev150", index, roomy=True, **more) for more in ({}, dict(unfold=True)))
        self.assertEqual(run.sha(a.prog.recipe()), run.sha(b.prog.recipe()))
        self.assertNotIn("unfold", a.info)
        self.assertEqual(b.info["unfold"], dict(asked=0, found=0, higher=0, narrow=0, on=False))
        self.assertLess(b.prog.notes["think_s"], a.prog.notes["think_s"])
        note = b.info["roomy"]
        self.assertAlmostEqual(note["think_s"], core.SETUP + note["asked"] + .0004 * note["checks"], delta=.006)

    def test_one_arm_and_the_usual_charge_stay_as_they_were(self):
        index = next(i for i in range(150) if sets.request("dev150", i)["task"] == "cup")
        a, b = (seen("dev150", index, **more) for more in ({}, dict(unfold=True)))
        self.assertEqual((a.info, a.prog.notes, run.sha(a.prog.recipe())), (b.info, b.prog.notes, run.sha(b.prog.recipe())))
        self.assertEqual([core.search_s(1000, how, item, 5) for how, item in (("c", "bowl"), ("c", "cup"), ("python: x", "cup"))], [3., 1.25, 2.])


class Stroke(unittest.TestCase):
    def test_the_longer_wipe_where_it_plans_and_the_usual_one_charged_where_not(self):
        usual, longer = (seen("once01", 36, roomy=True, **more) for more in ({}, dict(stroke=True)))

        def way(prog):
            x = [float(kin.forward(prog.arms[prog.primary], s.q1["ab".index(prog.primary)], (s.base1, 0., 0.))[0]) for s in prog.segments if s.name.startswith(("Press", "Wipe", "Stroke"))]
            return sum(abs(b - a) for a, b in zip(x, x[1:]))
        self.assertGreaterEqual(way(longer.prog), .1599)
        self.assertLess(way(usual.prog), .150)
        self.assertEqual((longer.info["stroke"]["on"], longer.info["stroke"]["m"]), (True, .160))
        self.assertEqual(longer.info["seen"]["assumes"], [controllers.ASSUMES["stroke"]])
        self.assertNotIn("stroke", usual.info)
        with mock.patch.object(controllers, "STROKE", 9.):          # nobody wipes nine metres
            none = seen("once01", 36, roomy=True, stroke=True)
        self.assertEqual(run.sha(none.prog.recipe()), run.sha(usual.prog.recipe()))
        self.assertFalse(none.info["stroke"]["on"])
        self.assertGreater(none.info["stroke"]["think_s"], 0.)
        self.assertAlmostEqual(none.prog.notes["think_s"], usual.prog.notes["think_s"] + none.info["stroke"]["think_s"], delta=.02)

    def test_who_does_not_wipe_never_hears_of_it(self):
        a, b = (seen("dev150", 0, roomy=True, **more) for more in ({}, dict(stroke=True)))
        self.assertEqual((a.info["roomy"], a.prog.notes, run.sha(a.prog.recipe())), (b.info["roomy"], b.prog.notes, run.sha(b.prog.recipe())))
        self.assertNotIn("stroke", b.info)


class Walls(unittest.TestCase):
    def room(self, index, **more):
        with mock.patch.object(controllers, "_plan", lambda case, room, options, think_s=0.: controllers.Plan(believed=room)):
            return seen("dev150", index, cabinet=True, rears=True, tops=True, **more).believed

    def test_partitions_farther_out_are_found_where_they_stand_and_take_no_edge_away(self):
        found = 0
        for index in range(30):
            case = sets.request("dev150", index)
            old, new = self.room(index), self.room(index, walls=True)
            if old is None or case["task"] in ("shelf", "drawer", "cupboard"):
                self.assertEqual(old, new)
                continue
            sides = [w for w in new.get("observed_sides", ()) if w.get("alone")]
            self.assertEqual([w for w in new.get("observed_sides", ()) if not w.get("alone")], list(old.get("observed_sides", ())))
            found += len(sides)
            for w in sides:
                self.assertTrue(see.FAR <= w["inner"] < see.FARTHER)
                self.assertLess(abs(w["inner"] - (.5 * case["room"]["aisle"] - .019)), .010, (index, w["sign"]))         # its face in the true room
            if sides and case["task"] in ("cup", "mug", "sink", "rack"):
                a, b = (edge.edges(World(settings(controllers.brief(case, {}), d), .02)) for d in (old, new))
                self.assertEqual(a, b)
        self.assertGreater(found, 8)

    def test_it_needs_the_nearer_ones(self):
        with self.assertRaises(ValueError):
            seen("dev150", 0, walls=True)


class Stem(unittest.TestCase):
    def test_a_spoon_is_held_like_a_usual_one_and_others_as_before(self):
        for index, more in ((79, True), (109, False)):
            case = sets.request("once01", index)
            room = dict(case["room"]) if more else dict(case["room"], item="block")
            brief = controllers.brief(case, {})
            old, new = (wide.Search(skills.make(brief, room), 0, stem) for stem in (False, True))
            z = [old.draw() for _ in range(300)]
            for x in z:
                (a, _), (b, _) = old.grasp(x), new.grasp(x)
                if more:                                                    # the same hand, 181 mm away along its own axis
                    away = kin.hand_axes(b)[:, 0]
                    np.testing.assert_allclose(b[:3], a[:3] - (.181 - x["xc"]) * away, atol=1e-12)
                    np.testing.assert_allclose(a[3:], b[3:])
                else:
                    np.testing.assert_array_equal(a, b)
                    self.assertEqual(old.value(x), new.value(x))
            self.assertAlmostEqual(new.spare, .0005 if more else 0.)

    def test_what_it_finds_passed_the_skills_own_check(self):
        old, new = (seen("once01", 79, cabinet=True, rears=True, tops=True, wide=dict(near=True, stem=stem)) for stem in (False, True))
        self.assertEqual((old.refusal, old.info["wide"]["tried"]), ("no_path", 0))
        self.assertIsNone(new.refusal)
        self.assertTrue(new.prog.check["feasible"])
        self.assertGreaterEqual(new.prog.screen, skills.make(controllers.brief(sets.request("once01", 79), {}), new.believed).near)
        self.assertGreater(new.prog.notes["think_s"], 10.)


class Draws(unittest.TestCase):
    def test_nobody_used_them_and_no_two_steps_share_one(self):
        gone, before = {(n, i) for n, x in json.loads(round6.USED.read_text()).items() for i in x}, set()
        for step, (switch, wanted, acts, _) in round6.STEPS.items():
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
        self.assertEqual(round6.sides("force2"), round6.sides("force"))
        self.assertEqual(round6.sides("force3"), round6.sides("force"))
        self.assertEqual(round6.planner(()), candidate.PLANNER["camera"])


class Second(unittest.TestCase):
    def test_it_is_the_verified_one_with_the_kept_steps_and_nothing_else(self):
        self.assertEqual(candidate6.PLANNER["known"], candidate.PLANNER["known"])        # known gained nothing by the steps
        self.assertEqual({**candidate6.PLANNER, **candidate6.TRIED}, candidate6.RAN)
        for c, planner in candidate6.RAN.items():
            self.assertEqual(planner, round6.planner(round6.KEPT, c))
            self.assertEqual({k: v for k, v in planner.items() if k in candidate.PLANNER[c] and k != "wide"}, {k: v for k, v in candidate.PLANNER[c].items() if k != "wide"})
        self.assertNotIn("force", candidate6.RAN["known"])
        for c, conditions_ in (("camera", ["none", "mid", "firstbuild", "firstbuild-high"]), ("known", ["mid", "firstbuild"])):
            jobs = list(candidate6.jobs(c))
            self.assertEqual({(j["set"], j["index"]) for j in jobs}, {(n, i) for n in ("once01", "dev150") for i in range(150)})
            self.assertTrue(all((j["controller"], j["conditions"], j["options"]) == (c, conditions_, candidate.OPTIONS) for j in jobs))
            self.assertTrue(all(j["planner"] == candidate6.RAN[c] for j in jobs))
            self.assertEqual(len(jobs), 300)
        self.assertNotIn("433", candidate6.SAY)


if __name__ == "__main__":
    unittest.main()
