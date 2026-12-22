"""Fast checks of the two-arm carton exchange planner (no dynamics)."""
import unittest
from math import pi

import numpy as np

from fable import kin, skills, skills_handoff as sh
from fable.g7 import requests
from fable.plan import Context, relative
from robot import home_domain as domain


def request(cell, index=0):
    case = dict([c for c in requests({"handoff"}, {cell})][index], mode="M")
    return case, domain.conditions(case)


class Exchange(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case, cls.room = request("item")
        cls.skill = sh.make(cls.case, cls.room)
        cls.prog = cls.skill.plan()

    def key_pose(self, rel, split, point=(.46, 0., .10)):
        """Both hands on the carton in the air: returns (self clearance, grasp clearance) in metres."""
        s, d = self.skill, self.room
        w, p = s.w, s.p
        base = d["drive"]
        where = (base, 0., 0.)
        origin = np.array([d["x"] + d["drive"], d["y"], d["z"]])
        top = sh.hold(d, 0, s.low + split)
        grip = top.pose(origin, d["yaw"])
        q_grip, margin = kin.inverse(w.arms["a"], grip, where, 1)
        self.assertGreater(margin, 0.)
        attach = relative(w, "a", q_grip, base)
        centre = np.array([base + point[0], point[1], d["z"] + point[2]])
        phi_a = -pi / 4. if rel else 0.
        low = sh.hold(d, rel, s.low)
        qa, ma = kin.inverse(w.arms["a"], top.pose(centre, phi_a), where, 1)
        qb, mb = kin.inverse(w.arms["b"], low.pose(centre, phi_a + rel * pi / 2.), where, 1)
        self.assertGreater(min(ma, mb), 0.)
        ctx = Context(base=base, gaps=(top.width, s.gap), held="ab", closed="a", attach=(attach,))
        q = np.stack([qa, qb])
        p.apply(ctx, q)
        _, own, grasp, _ = w.clearance(held="ab", carried=True, closed="a")
        # B shut on the carton as well: the pad sets of the two hands are now nearest.
        p.apply(ctx.moved(gaps=(top.width, low.width)), q)
        _, both, _, _ = w.clearance(held="ab", carried=True, closed="ab")
        return min(own, both), grasp, ctx, q

    def test_registry_dispatches_to_this_module(self):
        self.assertIsInstance(skills.make(self.case, self.room), sh.Handoff)

    def test_holds_are_level_pinches_across_the_right_faces(self):
        d = self.room
        a, b = d["dims"][:2]
        along, across = sh.hold(d, 0, .058), sh.hold(d, 1, .058)
        self.assertAlmostEqual(along.width, b)
        self.assertAlmostEqual(across.width, a)
        point = np.array([.7, .1, .8])
        pose = across.pose(point, .3)
        self.assertAlmostEqual(pose[2], .858)
        self.assertEqual(tuple(pose[3:]), (.3, 0., 0.))
        # The carton axis lies ``xc`` ahead of the wrist pitch axis along the hand.
        wrist = pose[:2] - .155 * np.array([np.cos(.3), np.sin(.3)])
        self.assertAlmostEqual(float(np.linalg.norm(point[:2] - wrist)), across.xc)
        self.assertAlmostEqual(across.carton_heading(.3), .3 - pi / 2.)

    def test_quarter_turn_holds_fit_together_and_same_heading_holds_do_not(self):
        s = self.skill
        own, grasp, _, _ = self.key_pose(rel=1, split=sh.SPLIT)
        self.assertGreaterEqual(own, s.p.own)
        self.assertGreaterEqual(grasp, s.p.grasp)
        own, grasp, _, _ = self.key_pose(rel=2, split=sh.SPLIT, point=(.50, 0., .10))
        self.assertGreaterEqual(own, s.p.own)
        # The inherited exchange: both hands from the same side, B's belt case under A's palm.
        own, _, _, _ = self.key_pose(rel=0, split=sh.SPLIT)
        self.assertLess(own, s.p.own)
        # Half a turn apart the two pad sets overlap in plan: the holds must be a pad height apart.
        own, _, _, _ = self.key_pose(rel=2, split=.100, point=(.50, 0., .10))
        self.assertLess(own, s.p.own)
        # A quarter turn apart each pad set crosses the other hand's carrier (pad 52 + carrier 26 mm).
        own, _, _, _ = self.key_pose(rel=1, split=.070)
        self.assertLess(own, s.p.own)

    def test_closed_may_name_one_hand(self):
        """A is shut on the carton; B's open pads must still keep the entry clearance."""
        s = self.skill
        w = s.w
        own, grasp, ctx, q = self.key_pose(rel=1, split=sh.SPLIT)
        self.assertGreaterEqual(grasp, s.p.grasp)
        # With B's jaws drawn in to the carton width its pads touch the faces: refused unless B is named shut.
        hb = sh.hold(self.room, 1, s.low)
        s.p.apply(ctx.moved(gaps=(ctx.gaps[0], hb.width)), q)
        self.assertLess(w.clearance(held="ab", carried=True, closed="a")[2], s.p.grasp)
        self.assertGreaterEqual(w.clearance(held="ab", carried=True, closed="ab")[2], s.p.grasp)
        self.assertGreaterEqual(w.clearance(held="ab", carried=True, closed=True)[2], s.p.grasp)
        # Nobody named shut: A's closed pads are in contact, so the inherited meaning still refuses.
        self.assertLess(w.clearance(held="ab", carried=True, closed=False)[2], s.p.grasp)

    def test_hand_world_adds_nothing_when_all_hands_agree(self):
        """Booleans and strings that name every or no holding hand give the shared routine's numbers."""
        from fable.world import World
        s = self.skill
        w = s.w
        _, _, ctx, q = self.key_pose(rel=1, split=sh.SPLIT)
        for gaps in ((ctx.gaps[0], s.gap), (ctx.gaps[0], sh.hold(self.room, 1, s.low).width)):
            s.p.apply(ctx.moved(gaps=gaps), q)
            for held in ("ab", "a", "b", ""):
                for closed in (True, False):
                    want = World.clearance(w, held=held, carried=True, closed=closed)
                    self.assertEqual(w.clearance(held=held, carried=True, closed=closed), want)
                    self.assertEqual(w.clearance(held=held, carried=True, closed=held if closed else ""), want)
            # A mixed state is never looser than "all shut" and never stricter than "all open".
            shut = World.clearance(w, held="ab", carried=True, closed=True)
            mixed = w.clearance(held="ab", carried=True, closed="a")
            opened = World.clearance(w, held="ab", carried=True, closed=False)
            self.assertEqual(mixed[:2], shut[:2])
            self.assertLessEqual(mixed[2], shut[2])
            self.assertGreaterEqual(mixed[2], opened[2])
            self.assertFalse("contacts" in vars(w))                  # the shared reader is restored

    def test_plan_has_the_scored_phase_structure(self):
        prog = self.prog
        self.assertIsNotNone(prog)
        names, grips = prog.names, prog.grips
        order = [names.index(n) for n in ("Grip", "Lift", "Receive", "Share", "Yield", "Separate", "Place",
                                          "Release", "Withdraw")]
        self.assertEqual(order, sorted(order))
        take, release = names.index("Grip") + 1, names.index("Release")
        self.assertTrue(all(grips[take:release]))                    # no unscored carry
        self.assertEqual(grips[names.index("Share")], "ab")
        self.assertEqual(grips[names.index("Yield")], "b")
        self.assertTrue(all(g == "a" for g in grips[take:names.index("Share")]))
        self.assertTrue(all(g == "b" for g in grips[names.index("Yield"):release]))
        self.assertTrue(all(g == "" for g in grips[release:]))
        self.assertEqual(prog.primary, "a")
        self.assertTrue(prog.check["feasible"])
        self.assertLessEqual(prog.check["speed_ratio"], .81)
        self.assertGreaterEqual(prog.screen, sh.FLOOR)
        self.assertEqual(prog.effort, sh.FORCE)

    def test_plan_reaches_goal_lift_and_retreat(self):
        prog, d = self.prog, self.room
        arms = prog.arms
        end = {seg.name: seg for seg in prog.segments}
        base = prog.scene["drive"]
        goal = sh.goal_point(d)
        put = kin.forward(arms["b"], end["Place"].q1[1], (base, 0., 0.))
        away = kin.forward(arms["b"], end["Withdraw"].q1[1], (base, 0., 0.))
        # B's wrist axis ends ``xc`` behind the vertical through the goal, at B's hold height.
        notes = prog.notes
        hb = sh.hold(d, notes["pick_turn"] + notes["rel"], self.skill.heights(notes["role"])[1])
        wrist = put[:2] - .155 * sh.heading(put)[:2]
        self.assertAlmostEqual(float(np.linalg.norm(goal[:2] - wrist)), hb.xc, places=6)
        self.assertAlmostEqual(put[2] - goal[2], hb.hk, places=6)
        self.assertGreater(float(np.linalg.norm(away[:3] - put[:3])), .065)
        meet = kin.forward(arms["a"], end["Receive"].q1[0], (base, 0., 0.))
        grip = kin.forward(arms["a"], end["Grip"].q1[0], (base, 0., 0.))
        self.assertGreaterEqual(meet[2] - grip[2], .044)             # the scored 40 mm clear lift

    def test_audit_passes_and_catches_a_planted_clash(self):
        s, prog = self.skill, self.prog
        ok, worst, where = s.audit(prog)
        self.assertTrue(ok, where)
        self.assertGreaterEqual(worst, sh.NEAR - 1e-9)
        # Push B's waiting pose into the held carton: the audit must refuse the program.
        i = prog.names.index("Receive")
        seg = prog.segments[i - 1]
        saved = seg.q1.copy()
        seg.q1[1] = prog.segments[i].q1[1]
        try:
            ok, _, where = s.audit(prog)
        finally:
            seg.q1[:] = saved
        self.assertFalse(ok)
        self.assertEqual(where[0], "Ready")

    def test_narrow_aisle_is_solved_by_standing_back(self):
        """0.93 m between the returns: outward elbows clear them only with both arms stretched."""
        case, room = request("room", 18)
        self.assertLess(room["aisle"], .95)
        skill = sh.make(case, room)
        stops = skill.stops()
        self.assertTrue(all(room["drive"] + shift >= -1e-9 for shift in stops))
        self.assertLess(min(stops), -.20)
        self.assertLess(stops[0], -.20)                              # far stops first in a narrow aisle
        self.assertGreater(self.skill.stops()[0], 0.)                # near stops first in an open room
        prog = skill.plan()
        self.assertIsNotNone(prog, skill.summary())
        self.assertEqual((prog.notes["branch"], prog.notes["branch_b"]), (1, 1))
        self.assertLess(prog.notes["shift_mm"], -150.)
        self.assertTrue(skill.audit(prog)[0])

    def test_stops_never_go_behind_the_start(self):
        case, room = request("room", 18)
        skill = sh.make(case, dict(room, drive=.10))
        stops = skill.stops()
        self.assertTrue(stops)
        self.assertAlmostEqual(min(stops), -.10)                     # the deepest stop is the start itself
        self.assertEqual(len(stops), len({round(x, 3) for x in stops}))

    def test_kept_key_poses_have_a_free_exchange(self):
        s, d = self.skill, self.room
        shift = s.stops()[0]
        pick = s.picks(shift, "high")[0]
        meets = s.meets(pick, 1)
        self.assertTrue(meets)
        for m in meets:
            self.assertIs(m["exchange"], True)
            # B starts its approach with the nose behind the near carton face, A retreats as far.
            self.assertGreaterEqual(float(np.linalg.norm(m["pose_b"][:3] - m["pre_b"][:3])), .068 - 1e-9)
            self.assertGreaterEqual(float(np.linalg.norm(m["pose_a"][:3] - m["back_a"][:3])), .068 - 1e-9)

    def test_column_route_descends_clear_and_reverses(self):
        s, d = self.skill, self.room
        w, p = s.w, s.p
        shift = s.stops()[0]
        base = d["drive"] + shift
        pick = s.picks(shift, "high")[0]
        q_pre, _ = kin.inverse(w.arms["a"], pick["pre"], (base, 0., 0.), pick["branch"])
        ctx = Context(base=base, gaps=s.gaps())
        q0, q1 = s.both(w.stow["a"], w.stow["b"]), s.both(q_pre, w.stow["b"])
        path, clearance = s.column(ctx, q0, q1, 0)
        self.assertTrue(np.array_equal(path[0], q0) and np.array_equal(path[-1], q1))
        self.assertGreaterEqual(clearance, sh.FLOOR)
        self.assertTrue(all(p.edge(ctx, u, v, sh.FLOOR) for u, v in zip(path, path[1:])))
        self.assertTrue(all(np.array_equal(q[1], w.stow["b"]) for q in path))      # only A moves
        # Straight down in the middle: one waypoint pair differs in the lift alone.
        drops = [np.flatnonzero(np.abs(v[0] - u[0]) > 1e-9).tolist() for u, v in zip(path, path[1:])]
        self.assertIn([0], drops)
        # The last leg is level and keeps the hand heading.
        self.assertAlmostEqual(path[-2][0, 0], q_pre[0])
        self.assertAlmostEqual(float(kin.wrap(path[-2][0, 1:4].sum() - q_pre[1:4].sum())), 0., places=6)
        back, _ = s.column(ctx, q1, q0, 0)
        self.assertTrue(all(np.array_equal(u, v) for u, v in zip(back, path[::-1])))

    def test_refuses_when_no_stop_is_clear(self):
        case, room = request("room", 3)
        blocked = dict(room, aisle=.50)   # side walls inside the stowed elbows at every stop
        skill = sh.make(case, blocked, checks=4000)
        self.assertIsNone(skill.plan())
        z = skill.summary()
        self.assertEqual(set(z), {"tried", "stages", "deepest", "witnesses"})
        self.assertTrue(z["stages"])


if __name__ == "__main__":
    unittest.main()
