"""Fast checks of the two-hand rim-pinch family (geometry, exact clearances, rigid segments)."""
import unittest
from math import cos, pi, sin

import numpy as np

from fable import kin, skills_bimanual as sb


class Frames(unittest.TestCase):
    def test_angles_reproduce_hand_axes(self):
        rng = np.random.default_rng(5)
        for _ in range(300):
            pose = np.r_[rng.normal(size=3), rng.uniform(-pi, pi), rng.uniform(-1., 1.8), rng.uniform(-2.3, 2.3)]
            R = kin.hand_axes(pose)
            found = False
            for yaw, pitch, roll in sb.angles(R[:, 0], R[:, 1]):
                np.testing.assert_allclose(kin.hand_axes(np.r_[0., 0., 0., yaw, pitch, roll]), R, atol=1e-7)
                found |= abs(kin.wrap(yaw - pose[3])) < 1e-6 and abs(pitch - pose[4]) < 1e-6
            self.assertTrue(found)

    def test_vertical_hand(self):
        (yaw, pitch, roll), = sb.angles([0., 0., -1.], [-1., 0., 0.])
        self.assertAlmostEqual(pitch, pi / 2)
        np.testing.assert_allclose(kin.hand_axes(np.r_[0., 0., 0., yaw, pitch, roll])[:, 1], [-1., 0., 0.], atol=1e-12)

    def test_placed_turns_with_the_article(self):
        rel = np.array([.1, .02, .05, .3, .9, -1.2])
        out = sb.placed(rel, (1., 2., .7, pi / 2))
        np.testing.assert_allclose(out, [1. - .02, 2. + .1, .75, .3 + pi / 2, .9, -1.2], atol=1e-12)

    def test_wall_hold_matches_inherited_rim_contact(self):
        # robot.rim_path.contact for a 173 mm bowl 66 mm high, shallow grip, heading 0.
        from robot import rim_path
        d = dict(item="bowl", dims=[.173, .173, .066, .39], x=0., y=0., z=0., yaw=0., mu=.6, shallow=True,
                 clearance=True, strategy="normal")
        first, width, _, _ = rim_path.contact(d)
        r, h = .0865, .066
        tilt = np.arctan2(r * .36, h - .004)
        depth = min(.010, .42 * h)
        holds = sb.wall_holds("x", [0., r - .004, h], pi / 2, tilt, 0., -(.029 - depth), inset=.003)
        best = min(holds, key=lambda z: np.abs(z.rel - first).max())
        np.testing.assert_allclose(best.rel, first, atol=1e-9)
        self.assertAlmostEqual(best.depth, depth)
        self.assertEqual(width, .008)

    def test_pad_faces_lie_in_the_wall_plane(self):
        for beta in (0., .6, -pi / 2, pi / 2):
            for hold in sb.wall_holds("x", [0., .1, .06], pi / 2, .5, beta, -.02):
                R = kin.hand_axes(np.r_[0., 0., 0., hold.rel[3:]])
                self.assertAlmostEqual(abs(R[:, 1] @ hold.normal), 1., places=9)   # jaws close along the normal
                self.assertAlmostEqual(R[:, 0] @ hold.normal, 0., places=9)


class Boxes(unittest.TestCase):
    def test_gap_of_parallel_and_tilted_boxes(self):
        eye = np.eye(3)
        half = np.array([.05, .05, .01])
        other = np.array([.022, .008, .052])
        self.assertAlmostEqual(sb.box_gap(np.zeros(3), eye, half, np.array([0., 0., .01 + .005 + .052]), eye, other), .005)
        self.assertAlmostEqual(sb.box_gap(np.zeros(3), eye, half, np.array([0., 0., .01 - .002 + .052]), eye, other), -.002)
        # Rotated about x by 0.3 rad: the lowest edge of the upper box sets the gap exactly.
        c, s = cos(.3), sin(.3)
        R = np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
        low = abs(R[2]) @ other
        gap = sb.box_gap(np.zeros(3), eye, half, np.array([0., 0., .01 + .004 + low]), R, other)
        self.assertAlmostEqual(gap, .004)


class Segments(unittest.TestCase):
    def setUp(self):
        lower = np.array([.17, -2.85, -2.94, -2.53, -1.005, -2.389])
        upper = np.array([1.30, 2.85, 2.94, 2.53, 1.805, 2.389])
        self.arms = {t: kin.Arm(s, .365, .235, .04, .155, lower, upper) for t, s in (("a", 1), ("b", -1))}

    def test_rigid_carry_keeps_the_hands_on_the_article(self):
        velocity = np.tile([.18, 1.8, 1.8, 2.75, 1.65, 2.75], (2, 1))
        rels = {"a": np.array([0., .09, .08, -pi / 2, 1.1, -pi / 2]), "b": np.array([0., -.09, .08, pi / 2, 1.1, -pi / 2])}
        art0 = np.array([.55, .15, .75, 0.])
        art1 = np.array([.55, -.05, .80, .66])
        stow = np.stack([kin.inverse(self.arms[t], sb.placed(rels[t], art0))[0] for t in "ab"])
        c = dict(room=dict(item="bowl"))
        prog = sb.PairProgram(c, self.arms, velocity, stow)
        prog.add("Grip", 1., grip="ab")
        prog.carry("Transfer", 1., {t: (rels[t], 1) for t in "ab"}, art0, art1)
        prog.add("Release", 1.)
        prog.finish()
        self.assertTrue(prog.check["feasible"], prog.check)
        seg = prog.segments[1]
        for t in np.linspace(seg.t0, seg.t1 - 1e-6, 23):
            _, q, _, _, grip = prog.at(t)
            self.assertEqual(grip, "ab")
            hands = [kin.forward(self.arms[k], q[i]) for i, k in enumerate("ab")]
            # The two TCPs stay a fixed distance apart and turn together.
            self.assertAlmostEqual(np.linalg.norm(hands[0][:3] - hands[1][:3]), .18, places=9)
            self.assertAlmostEqual(kin.wrap(hands[0][3] - hands[1][3] + pi), 0., places=9)
        self.assertIsInstance(prog.recipe()[1][-1], list)
        # Wrist speed use stays inside the reference limits chosen for the voltage audit.
        self.assertLessEqual(prog.check["ratios"][3:].max(), .61)

    def test_retreat_distance(self):
        self.assertTrue(hasattr(sb.Bimanual, "retreats"))
        put = [np.zeros(6)]
        clear = [np.array([0., .01, .02, 0., 0., 0.])]
        for poses in sb.Bimanual.retreats(None, put, clear):
            self.assertGreaterEqual(np.linalg.norm(poses[0][:3]), sb.RETREAT - 1e-9)


class Skill(unittest.TestCase):
    """One familiar and one changed-room request of the frozen development set, planning only."""

    @classmethod
    def setUpClass(cls):
        from robot import home_domain as domain
        from fable import g7
        cls.cases = {}
        for task, cell in (("bin", "same"), ("bowl", "room"), ("plate", "both")):
            case = dict(g7.requests({task}, {cell}, blocks=[0])[0], mode="M")
            cls.cases[task] = case, domain.conditions(case)

    def test_bin_plan_is_a_timed_two_hand_carry(self):
        skill = sb.make(*self.cases["bin"])
        prog = skill.plan()
        self.assertIsNotNone(prog)
        self.assertTrue(prog.check["feasible"])
        self.assertGreaterEqual(prog.screen, .004)
        self.assertEqual(prog.scene["strategy"], "normal")
        names = prog.names
        self.assertEqual([n for n in names if n in ("Grip", "Lift", "Release")], ["Grip", "Lift", "Release"])
        carried = [seg for seg in prog.segments if isinstance(seg, sb.Rigid)]
        self.assertGreaterEqual(len(carried), 3)
        self.assertTrue(all(seg.grip == "ab" for seg in carried))
        # Both arms share every segment, so they start and stop together.
        self.assertTrue(all(len(seg.holds) == 2 for seg in carried))
        z = skill.summary()
        self.assertEqual(set(z), {"tried", "stages", "deepest", "witnesses"})
        self.assertGreaterEqual(z["tried"], 1)
        self.assertGreater(skill.p.calls, 0)

    def test_dish_holds_sit_on_wall_panels(self):
        skill = sb.make(*self.cases["bowl"])
        w = skill.w
        step = 360. / skill.room.get("facets", 16)
        pairs = skill.pairs()
        self.assertTrue(any(z[3] == 0 for z in pairs) and any("/" in z[0] for z in pairs))
        self.assertTrue(any(z[0].startswith("level") for z in pairs))
        # Headings of the wall panels of the planning copy, seen from the middle of the dish.
        self.assertNotEqual(skill.room["yaw"], 0.)
        self.assertEqual(skill.art0[3], skill.room["yaw"])
        walls = [g for g in range(w.m.ngeom) if w.names[g].startswith("wall")]
        centre = w.obj_home[:2]
        panels = np.array([np.degrees(np.arctan2(*(w.v.geom_xpos[g][:2] - centre)[::-1])) for g in walls])
        self.assertTrue(pairs[0][0].startswith("down"))
        for n, (label, ha, hb, rank) in enumerate(pairs):
            for hold in (ha, hb):
                azimuth = np.degrees(np.arctan2(hold.normal[1], hold.normal[0]))
                room = azimuth + np.degrees(skill.art0[3])
                off = np.abs((panels - room + 180.) % 360. - 180.).min() / step
                if label.startswith("down"):
                    # Hands down the wall: the middle of a panel first, then corners and quarter points.
                    self.assertAlmostEqual(4. * off, round(4. * off), places=4, msg=label)
                    if n == 0:
                        self.assertAlmostEqual(off, 0., places=4, msg=label)
                else:
                    # Hands along the rim: across the corner of two panels.
                    self.assertAlmostEqual(off, .5, places=4, msg=label)
            apart = np.degrees(np.arccos(np.clip(ha.normal[:2] @ hb.normal[:2] / np.linalg.norm(ha.normal[:2])
                                                 / np.linalg.norm(hb.normal[:2]), -1., 1.)))
            self.assertGreaterEqual(apart, 125. - 1e-6, label)
            self.assertEqual(rank % 2 == 1, "/" in label)
            # Near-side pairs carry the moment of the dish: bounded, and held with more force as it grows.
            self.assertEqual("/" in label, label in skill.moment)
            force = skill.effort(label)
            self.assertGreaterEqual(force, skill.force)
            self.assertLessEqual(force, sb.FORCE_MOST)
            if label in skill.moment:
                self.assertLessEqual(skill.moment[label], sb.MOMENT)
                mass, radius = skill.room["dims"][3], .5 * skill.room["dims"][0]
                self.assertAlmostEqual(skill.moment[label], 9.81 * mass * radius * np.cos(np.radians(.5 * apart)), places=6)
            if not label.startswith("down"):
                self.assertEqual(force, skill.force)
        near = [skill.moment[z[0]] for z in pairs if z[3] == 1]
        self.assertEqual(near, sorted(near))
        self.assertEqual([z[3] for z in pairs], sorted(z[3] for z in pairs))

    def test_exact_box_distance_on_the_planning_copy(self):
        skill = sb.make(*self.cases["plate"])
        w = skill.w
        label, ha, hb, _ = skill.pairs()[0]
        tips, rest, pinch, fingers, body = sb.hand_fit(w, "a", ha, skill.art0[3], skill.gap)
        self.assertTrue(pinch)
        self.assertGreater(tips, 0.)
        self.assertLess(tips, .5 * skill.gap)
        # Every reported box pair is at least as far apart as its separating-axis gap.
        import mujoco as mj
        for (g1, g2), dist in w.pairs().items():
            if dist is None:
                gap = sb.box_gap(w.v.geom_xpos[g1], w.v.geom_xmat[g1].reshape(3, 3), w.m.geom_size[g1],
                                 w.v.geom_xpos[g2], w.v.geom_xmat[g2].reshape(3, 3), w.m.geom_size[g2])
                self.assertGreaterEqual(w.exact(g1, g2), gap - 1e-12)
        room, own, grasp, pair = w.clearance(held="a")
        self.assertLessEqual(max(room, own, grasp), w.margin)
        self.assertTrue(hasattr(w, "own_pair") and hasattr(w, "grasp_pair"))

    def test_broad_phase_loses_no_box_pair(self):
        skill = sb.make(*self.cases["bowl"])
        w = skill.w
        rng = np.random.default_rng(3)
        base = skill.room["drive"]
        found = 0
        for _ in range(12):
            q = [rng.uniform(w.arms[t].lower, w.arms[t].upper) for t in "ab"]
            w.set(q[0], q[1], (base, 0., 0.), (.03, .03))
            near = w.near_boxes()
            for g1, g2 in zip(w._first.tolist(), w._second.tolist()):
                gap = sb.box_gap(w.v.geom_xpos[g1], w.v.geom_xmat[g1].reshape(3, 3), w.m.geom_size[g1],
                                 w.v.geom_xpos[g2], w.v.geom_xmat[g2].reshape(3, 3), w.m.geom_size[g2])
                if gap < w.margin:
                    self.assertAlmostEqual(near[(g1, g2)], gap, places=12)
                    found += 1
                else:
                    self.assertNotIn((g1, g2), near)
        self.assertGreater(found, 20)


class Wrists:
    """Stand-in for the monitor: vertical wrist forces of both arms."""

    def __init__(self):
        self.forces = [np.array([0., 0., 12.]), np.array([0., 0., 12.])]


class Touchdown(unittest.TestCase):
    def setUp(self):
        class Plan:
            names = ["Grip", "Lift", "Tare", "Place", "Land", "Release", "Clear"]
            path = type("P", (), {"t": [0., 1., 2., 2.4, 3.8, 4.68, 5.93, 7.]})()
            effort = 9.
        self.plan = Plan()
        self.landing = sb.Landing(7, self.plan, down=.003)
        self.goals = np.zeros((2, 6))

    def run_until(self, t1, height, stiffness=8000., start=2.):
        """Drive the regulator against a support ``height`` below the planned end of the descent."""
        mon, servo = Wrists(), object()
        out = self.goals
        for t in np.arange(start, t1, .005):
            trim = out[0, 0]
            hover = .0065 * min(1., max(0., (3.8 - t) / 1.4))  # planned descent of the Place segment
            press = max(0., -(hover + trim + height)) * stiffness      # support reaction on the article
            for f in mon.forces:
                f[2] = 12. - .5 * press
            out = self.landing(float(t), "x", self.goals, servo, mon)
        return out

    def test_sinks_until_the_support_carries_the_target(self):
        out = self.run_until(4.68, .0012)
        self.assertTrue(np.array_equal(self.goals, np.zeros((2, 6))))          # input goals untouched
        self.assertAlmostEqual(out[0, 0], out[1, 0])                           # both lifts alike
        self.assertTrue(np.all(out[:, 1:] == 0.))
        self.assertLess(out[0, 0], -.0012)
        self.assertGreater(out[0, 0], -.0020)
        self.assertAlmostEqual(self.landing.force, sb.Landing.TARGET, delta=1.2)
        # The support is felt: the grip is eased before the jaws open.
        self.assertEqual(self.plan.effort, sb.Landing.SOFT)

    def test_travel_is_limited_and_released_after_the_jaws_open(self):
        out = self.run_until(4.68, .0100)
        self.assertAlmostEqual(out[0, 0], -.003)
        self.assertEqual(self.plan.effort, 9.)                                 # nothing felt: full grip
        out = self.run_until(5.3, .0100, start=4.68)
        self.assertAlmostEqual(out[0, 0], -.003)                               # kept while the jaws open
        out = self.run_until(5.95, .0100, start=5.3)
        self.assertTrue(np.all(out == 0.))

    def test_rises_when_the_article_arrives_low_and_restarts_for_a_second_run(self):
        out = self.run_until(4.68, -.0010)
        self.assertGreater(out[0, 0], 0.)
        self.assertLessEqual(out[0, 0], sb.Landing.UP)
        first = self.landing.log[:5]
        self.assertLess(self.plan.effort, 9.)
        self.landing(0., "x", self.goals, object(), Wrists())
        self.assertEqual(self.plan.effort, 9.)                                 # second run starts with the full grip
        self.run_until(4.68, -.0010, start=0.)
        self.assertEqual(self.landing.log[:5], first)


if __name__ == "__main__":
    unittest.main()
