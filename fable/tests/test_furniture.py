"""Fast checks of the furniture-opening skill (drawer pull, cupboard swing). Kinematic only."""
import unittest

import numpy as np

from fable import kin, skills, skills_furniture as furniture
from fable.g7 import requests
from fable.plan import Context
from fable.program import TAGS
from robot import home_domain as domain, home_motion as motion


def request(task, cell="same", index=0):
    case = dict(requests({task}, {cell}, blocks=[0])[index], mode="M")
    return case, domain.conditions(case)


class HandlePath(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.skill = {}
        for task in ("drawer", "cupboard"):
            case, room = request(task)
            cls.skill[task] = skills.make(case, room)

    def test_registry_dispatches_to_this_module(self):
        for task, skill in self.skill.items():
            self.assertIsInstance(skill, furniture.Furniture)
            self.assertEqual(skill.kind, task)
            self.assertTrue(hasattr(skill, "p"))

    def test_planning_copy_moves_the_bar_as_the_handle_model_says(self):
        """World.set(opening=...) moves the scored article body exactly along Handle.pose."""
        for task, skill in self.skill.items():
            w, h, d = skill.w, skill.h, skill.room
            hold = skill.holds()[0]
            for opening in np.linspace(0., furniture.TRAVEL[task][0], 7):
                w.set(base=(d["drive"], 0., 0.), opening=float(opening))
                position, rotation = w.article_pose()
                pose = h.pose(hold, float(opening))
                self.assertLess(np.abs(position - pose[:3]).max(), 1e-9, task)
                heading = np.arctan2(rotation[1, 0], rotation[0, 0])
                self.assertAlmostEqual(heading, pose[3] - hold.yaw, places=9)
            # The commanded opening reproduces the destination the scorer was written against.
            goal, turn = motion.destination(d)
            goal[0] += d["drive"]
            end = h.pose(hold, furniture.TRAVEL[task][0])
            self.assertLess(np.abs(end[:3] - goal).max(), 1e-9)
            self.assertAlmostEqual(end[3] - hold.yaw, turn, places=9)

    def test_every_commanded_travel_passes_the_scored_opening_with_margin(self):
        for task, values in furniture.TRAVEL.items():
            self.assertTrue(all(a > b for a, b in zip(values, values[1:])))
            self.assertGreater(min(values) - furniture.GATE[task], .010 if task == "drawer" else np.radians(1.5))

    def test_open_door_is_seen_by_the_clearance_query(self):
        """A hand parked where the door front will swing is clear while shut and clashes when open."""
        skill = self.skill["cupboard"]
        w, p, d, h = skill.w, skill.p, skill.room, skill.h
        base = d["drive"]
        # A point the opened front panel sweeps through, 200 mm below the bar and 30 mm behind it.
        swung = h.pose(skill.holds()[0], .56)
        target = np.array([swung[0] + .03, swung[1], swung[2] - .20, 0., 0., 0.])
        q, margin = kin.inverse(w.arms["b"], target, (base, 0., 0.), 1)
        self.assertGreaterEqual(margin, 0.)
        both = np.stack([w.stow["a"], q])
        shut, _, _ = p.clearance(Context(base=base, opening=0.), both)
        open_, pair, _ = p.clearance(Context(base=base, opening=.56), both)
        self.assertGreater(shut, .008)
        self.assertLess(open_, 0.)
        self.assertIn(pair[1], ("front", "bar", "post-1", "post1"))

    def test_swing_segment_keeps_the_hand_fixed_in_the_door_frame(self):
        skill = self.skill["cupboard"]
        w, d, h = skill.w, skill.room, skill.h
        hold = skill.holds()[0]
        tag, branch, base = "a", 1, d["drive"] - .07
        prog = furniture.Motion(skill.c, w.arms, np.tile(w.b.d.velocity, (2, 1)),
                                np.stack([w.stow["a"], w.stow["b"]]))
        prog.base = base
        q0, margin = kin.inverse(w.arms[tag], h.pose(hold, 0.), (base, 0., 0.), branch)
        self.assertGreaterEqual(margin, 0.)
        prog.q[0] = q0
        seg = prog.swing("Pull", 3.68, tag, h.hinge, .56, branch, grip=tag)
        self.assertGreaterEqual(prog.reach, 0.)
        first = None
        for s in np.linspace(0., 1., 23):
            q = seg.joints(float(s), w.arms, base)
            w.set(q[0], q[1], (base, 0., 0.), opening=float(.56 * s))
            position, rotation = w.article_pose()
            tcp, axes = w.tcp(tag)
            here = np.r_[(tcp - position) @ rotation, (rotation.T @ axes).ravel()]
            first = here if first is None else first
            self.assertLess(np.abs(here - first).max(), 1e-9)
            self.assertLess(np.abs(tcp - position).max(), 1e-9)      # the TCP stays on the bar centre
        # Peak joint speed respects the fraction of the modelled limits used by fable.program.
        prog.add("Release", 1.25)
        prog.finish()
        self.assertTrue(prog.check["feasible"])
        self.assertLessEqual(prog.check["speed_ratio"], .81)
        self.assertEqual(len(prog.recipe()[0]), 10)                 # arc data enter the motion hash


class Planning(unittest.TestCase):
    def check(self, task):
        case, room = request(task)
        skill = skills.make(case, room)
        prog = skill.plan()
        self.assertIsNotNone(prog, skill.summary())
        self.assertTrue(prog.check["feasible"])
        names = prog.names
        i, j = names.index("Grip"), names.index("Release")
        self.assertLess(i, j)
        tag = prog.primary
        # The scorer needs the holding arm flagged from the grip until the release.
        self.assertTrue(all(g == tag for g in prog.grips[i:j]))
        self.assertTrue(all(g == "" for g in prog.grips[:i] + prog.grips[j:]))
        self.assertGreaterEqual(prog.screen, furniture.FLOOR)
        summary = skill.summary()
        self.assertEqual(set(summary), {"tried", "stages", "deepest", "witnesses"})
        self.assertGreater(summary["tried"], 0)
        # The planned stop is reported to the scorer through the shifted room description.
        self.assertAlmostEqual(prog.c["room"]["drive"] + prog.c["room"]["x"], room["drive"] + room["x"], places=6)
        # Replay the reference against the planning copy: closed hand on the bar during the pull,
        # the open hand at least 60 mm from its release position at the end.
        w, h = skill.w, skill.h
        k = TAGS.index(tag)
        t0, t1 = prog.path.t[names.index("Pull")], prog.path.t[j]
        gate = furniture.GATE[task]
        opened = 0.
        for t in np.linspace(t0, t1, 15):
            _, q, base, _, grip = prog.at(float(t))
            pose = kin.forward(w.arms[tag], q[k], (base, 0., 0.))
            if task == "drawer":
                opened = h.origin[0] - pose[0]
                self.assertLess(np.abs(pose[1:3] - h.origin[1:]).max(), 1e-9)
            else:
                opened = pose[3]
                self.assertLess(np.abs(pose[:3] - h.pose(skill.holds()[0], opened)[:3]).max(), 1e-9)
        self.assertGreater(opened, gate)
        _, q, base, _, _ = prog.at(prog.duration)
        end = kin.forward(w.arms[tag], q[k], (base, 0., 0.))
        self.assertGreaterEqual(np.linalg.norm(end[:3] - pose[:3]), .06)

    def test_drawer_plan(self):
        self.check("drawer")

    def test_cupboard_plan(self):
        self.check("cupboard")

    def test_preference_order_of_validated_candidates(self):
        case, room = request("drawer")
        skill = furniture.make(case, room)
        hold = skill.holds()[0]
        ref = dict(branch=1, retreat="back", travel=skill.travels[0], hold=hold, comfort=.2)
        full = skill.w.margin
        self.assertEqual(skill.cost(full, ref), 0.)
        worse = [dict(ref, branch=-1), dict(ref, retreat="back-roll"), dict(ref, retreat="slide+"),
                 dict(ref, travel=skill.travels[-1]), dict(ref, comfort=.02), dict(ref, hold=skill.holds(1)[0])]
        for z in worse:
            self.assertGreater(skill.cost(full, z), 0.)
        # Two millimetres of lost clearance outweigh any single posture or withdrawal preference
        # except a nearly singular or limit-bound arm.
        for z in worse:
            if z["comfort"] > .05:
                self.assertLess(skill.cost(full, z), skill.cost(full - .0035, ref))
        self.assertLess(skill.cost(full, dict(ref, retreat="back-roll")), skill.cost(full, dict(ref, retreat="slide-")))

    def test_search_restrictions_and_travel_floor(self):
        case, room = request("cupboard")
        with self.assertRaises(ValueError):
            furniture.make(case, room, travels=[furniture.GATE["cupboard"]])
        with self.assertRaises(ValueError):
            furniture.make(case, room, effort=33.)
        self.assertEqual(furniture.make(case, room, arms="b", effort=12.).plan().effort, 12.)
        # one arm keeps the forced searches short; the two-arm variants were run in dynamics
        for options, expect in ((dict(arms="b"), dict(arm="b")), (dict(arms="b", branches=[-1]), dict(branch=-1)),
                                (dict(arms="b", only=["slide+"]), dict(arm="b", retreat="slide+")),
                                (dict(arms="b", only=["square+20"]), dict(hold="square+20")),
                                (dict(travels=[.455]), dict(travel=np.degrees(.455)))):
            prog = furniture.make(case, room, **options).plan()
            self.assertIsNotNone(prog, options)
            for key, value in expect.items():
                if isinstance(value, float):
                    self.assertAlmostEqual(prog.notes[key], value, places=6)
                else:
                    self.assertEqual(prog.notes[key], value)

    def test_familiar_request_gets_the_reference_shaped_action(self):
        for task in ("drawer", "cupboard"):
            case, room = request(task)
            prog = skills.make(case, room).plan()
            notes = prog.notes
            self.assertEqual((notes["branch"], notes["retreat"], notes["hold"]),
                             (1, "back", "level" if task == "drawer" else "square"))
            self.assertAlmostEqual(notes["clearance_mm"], 12.)
            self.assertAlmostEqual(notes["cost"], 0.)
            self.assertEqual(prog.effort, furniture.EFFORT)
            self.assertLess(prog.effort, 31.5)      # force limit of the modelled jaw drive law

    def test_changed_room_request_missed_by_the_baseline_is_planned_fully_clear(self):
        """homesone drawer, changed room, seed 12420230: the frozen controller ran its outward
        upper arm 38 mm into a side return. A clear action exists on the same hardware."""
        case = next(dict(c, mode="M") for c in requests({"drawer"}, {"room"}, blocks=[0]) if c["seed"] == 12420230)
        room = domain.conditions(case)
        self.assertLess(room["aisle"], 1.0)
        skill = skills.make(case, room)
        prog = skill.plan()
        self.assertIsNotNone(prog, skill.summary())
        self.assertGreaterEqual(prog.screen, skill.p.need)

    def test_unreachable_handle_is_refused(self):
        case, room = request("drawer")
        far = dict(room, x=room["x"] + .60, wall=room["wall"] + .60)
        skill = furniture.make(case, far)
        self.assertIsNone(skill.plan())
        summary = skill.summary()
        self.assertEqual(summary["deepest"], "reach")
        self.assertGreater(summary["tried"], 0)

    def test_boxed_in_robot_is_refused_not_executed(self):
        """Returns that leave no room for either elbow anywhere must give a refusal with witnesses."""
        case, room = request("drawer", "room")
        tight = dict(room, aisle=.50)
        skill = furniture.make(case, tight)
        self.assertIsNone(skill.plan())
        summary = skill.summary()
        self.assertIn(summary["deepest"], furniture.STAGES)
        self.assertTrue(summary["witnesses"])


if __name__ == "__main__":
    unittest.main()
