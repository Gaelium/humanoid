import unittest

import numpy as np

from fable import skills
from fable.g7 import requests
from robot import home_domain as domain


def request(task, cell, seed):
    case = next(c for c in requests({task}, {cell}) if c["seed"] == seed)
    case = dict(case, mode="M")
    return case, domain.conditions(case)


class Rules(unittest.TestCase):
    def test_squeeze_grows_for_slick_tapered_walls_and_is_bounded(self):
        plain = dict(dims=[.07, .07, .11, .15], mu=.7)
        slick = dict(dims=[.087, .087, .092, .27], mu=.257, base_fraction=.809)
        self.assertEqual(skills.squeeze(plain, 9.), 9.)
        self.assertGreater(skills.squeeze(slick, 9.), 15.)
        self.assertLessEqual(skills.squeeze(dict(slick, mu=.05), 9.), 22.)

    def test_moved_grasp_follows_the_article(self):
        tcp = np.array([.6, .2, 1., .3, np.pi / 2, 0.])
        origin = np.array([.58, .21, .9])
        goal = np.array([.55, .06, .9])
        out = skills.moved_grasp(tcp, origin, goal, .66)
        self.assertAlmostEqual(np.hypot(*(out[:2] - goal[:2])), np.hypot(*(tcp[:2] - origin[:2])))
        self.assertAlmostEqual(out[3], .96)
        self.assertAlmostEqual(out[2], tcp[2])

    def test_unique_angles_drops_near_duplicates(self):
        self.assertEqual(len(skills.unique_angles([0., .01, .5, .5 + 2 * np.pi, -.5])), 3)


class Planning(unittest.TestCase):
    def test_changed_room_cup_refused_by_the_baseline_is_planned_without_a_clash(self):
        # homesone case 2: the baseline predicts a 41 mm forearm-cabinet clash.
        case, room = request("cup", "room", 12420002)
        skill = skills.make(case, room)
        program = skill.plan()
        self.assertIsNotNone(program)
        self.assertTrue(program.check["feasible"])
        self.assertGreaterEqual(program.screen, skills.FLOOR - 1e-9)
        for name in ("Grip", "Release"):
            self.assertIn(name, program.names)
        self.assertLessEqual(program.notes["place_shift_mm"], 1000. * skills.SHIFT + 1e-6)

    def test_placement_moves_inside_tolerance_only_when_a_canister_crowds_the_goal(self):
        case, room = request("cup", "room", 12420302)
        skill = skills.make(case, room)
        origin = np.array([room["x"] + room["drive"], room["y"], room["z"]])
        goal, _ = skills.goal_pose(room)
        moved = skill.placements(origin, goal)
        self.assertGreater(len(moved), 1)
        self.assertLessEqual(np.linalg.norm(moved[0][:2] - goal[:2]), skills.SHIFT + 1e-9)
        case, room = request("cup", "same", 12420000)
        skill = skills.make(case, room)
        origin = np.array([room["x"] + room["drive"], room["y"], room["z"]])
        goal, _ = skills.goal_pose(room)
        self.assertEqual(len(skill.placements(origin, goal)), 1)

    def test_unknown_task_has_no_skill(self):
        self.assertIsNone(skills.make(dict(seed=0), dict(item="towel")))


if __name__ == "__main__":
    unittest.main()
