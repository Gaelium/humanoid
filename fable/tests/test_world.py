"""The planning copy must see every near contact inside its detection band."""
import unittest

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from robot import home_domain as domain

from fable import exact, g7, world

KIND = {int(mj.mjtGeom.mjGEOM_BOX): "box", int(mj.mjtGeom.mjGEOM_CAPSULE): "capsule",
        int(mj.mjtGeom.mjGEOM_CYLINDER): "cylinder", int(mj.mjtGeom.mjGEOM_SPHERE): "sphere"}


def sink_world():
    case = dict(next(c for c in g7.requests({"sink"}, {"room"}) if c["seed"] == 12422250), mode="M")
    room = domain.shift(domain.conditions(case), .0691765)
    return world.World(world.settings(case, room))


def shape(w, g):
    return (KIND[int(w.m.geom_type[g])], w.v.geom_xpos[g].copy(), w.v.geom_xmat[g].reshape(3, 3).copy(),
            w.m.geom_size[g].copy())


def reported(w):
    out = {}
    for g1, g2, dist in w.contacts():
        key = tuple(sorted((g1, g2)))
        out[key] = min(out.get(key, 1.), dist)
    return out


def edge_enters(a, b):
    """True if an edge of box ``a`` passes through box ``b`` (direct slab test, no distances)."""
    (pa, ra, sa), (pb, rb, sb) = a, b
    for corner, axis in exact.EDGES:
        start = exact.SIGNS[corner] * sa
        end = start.copy()
        end[axis] = sa[axis]
        p0, p1 = ((pa + ra @ x - pb) @ rb for x in (start, end))
        t0, t1 = 0., 1.
        for k in range(3):
            d = p1[k] - p0[k]
            if abs(d) < 1e-15:
                if abs(p0[k]) > sb[k]:
                    t0, t1 = 1., 0.
                    break
                continue
            lo, hi = sorted(((-sb[k] - p0[k]) / d, (sb[k] - p0[k]) / d))
            t0, t1 = max(t0, lo), min(t1, hi)
            if t0 > t1:
                break
        if t0 <= t1:
            return True
    return False


def boxes_meet(a, b):
    return edge_enters(a, b) or edge_enters(b, a)


class Exact(unittest.TestCase):
    def test_box_distance_agrees_with_an_independent_reference(self):
        rng = np.random.default_rng(3)
        for trial in range(150):
            sa, sb = rng.uniform(.004, .3, 3), rng.uniform(.004, .3, 3)
            ra = Rotation.random(random_state=int(rng.integers(1 << 30))).as_matrix()
            rb = ra if trial % 3 == 0 else Rotation.random(random_state=int(rng.integers(1 << 30))).as_matrix()
            pa = rng.uniform(-.2, .2, 3)
            pb = pa + rng.uniform(-.5, .5, 3)
            d = exact.box_box(pa, ra, sa, pb, rb, sb)
            # Overlap is decided by an edge passing through the other box, separation by
            # alternating projections: neither shares code with ``box_box``.
            self.assertEqual(d <= 0., boxes_meet((pa, ra, sa), (pb, rb, sb)))
            if d > 0.:
                self.assertAlmostEqual(d, exact.reference(("box", pa, ra, sa), ("box", pb, rb, sb)), delta=2e-6)
            self.assertAlmostEqual(d, float(exact.boxes(*(x[None] for x in (pa, ra, sa, pb, rb, sb)))[0]), places=12)


class Band(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.w = sink_world()

    def test_every_body_carries_the_margin_of_its_geoms(self):
        m = self.w.m
        for body in range(m.nbody):
            own = m.geom_bodyid == body
            if own.any():
                self.assertGreaterEqual(m.body_margin[body], m.geom_margin[own].max())

    def test_yoke_half_a_millimetre_from_a_wall_unit_face_is_reported(self):
        # Carry pose of an early plan for this request: the bounding boxes of the wrist yoke and
        # the wall unit do not overlap, so a stale body margin hid the pair completely and the
        # yoke touched the unit in the delayed-control run.
        w = self.w
        w.set(np.array([1.211, 1.560387, -2.664569, 1.104182, 1.570796, 0.]),
              np.array([1.078977, -.462541, 1.036106, -.243566, 1.15, 0.]), base=(.2843735, 0., 0.),
              gaps=(.0912154, .0912154))
        a, b = w.m.geom("byoke").id, w.m.geom("upper_unit").id
        true = exact.box_box(*shape(w, a)[1:], *shape(w, b)[1:])
        self.assertAlmostEqual(true, .00057, delta=.0001)
        self.assertAlmostEqual(reported(w)[tuple(sorted((a, b)))], true, delta=5e-5)
        room, _, _, witness = w.clearance()
        self.assertLess(room, .001)
        self.assertEqual(set(witness), {"byoke", "upper_unit"})

    def test_no_robot_part_near_the_room_is_missed(self):
        """Random arm poses: every robot-to-room pair closer than 9 mm by the independent
        reference must be reported by the collider, within 0.3 mm."""
        w = self.w
        m, v = w.m, w.v
        rng = np.random.default_rng(5)
        robot = [g for g in np.flatnonzero(w.robot) if int(m.geom_type[g]) in KIND and m.geom_contype[g]]
        static = [g for g in np.flatnonzero(w.static) if int(m.geom_type[g]) in KIND and m.geom_contype[g]]
        low, high = w.arms["a"].lower, w.arms["a"].upper
        checked = 0
        for _ in range(40):
            qa = rng.uniform(low, high)
            qb = rng.uniform(w.arms["b"].lower, w.arms["b"].upper)
            w.set(qa, qb, base=(.2843735 + rng.uniform(-.1, .1), 0., 0.))
            seen = reported(w)
            for g in robot:
                for o in static:
                    gap = np.linalg.norm(v.geom_xpos[g] - v.geom_xpos[o]) - m.geom_rbound[g] - m.geom_rbound[o]
                    if gap > .009:
                        continue
                    a, b = shape(w, g), shape(w, o)
                    if a[0] == b[0] == "box":
                        # Truth for box pairs is the closed form (checked above); this still
                        # tests the pair filter and the reach prefilter of the planning copy.
                        true = exact.box_box(*a[1:], *b[1:])
                    else:
                        true = exact.reference(a, b, iterations=1500)
                    if 1e-4 < true < .009:
                        checked += 1
                        key = tuple(sorted((int(g), int(o))))
                        self.assertIn(key, seen, (m.geom(g).name, m.geom(o).name, true))
                        self.assertAlmostEqual(seen[key], true, delta=3e-4, msg=(m.geom(g).name, m.geom(o).name))
        self.assertGreater(checked, 20)


class Tied(unittest.TestCase):
    """Shared lift carriage: a parked arm rides at the lift of the working arm."""

    @classmethod
    def setUpClass(cls):
        from robot import home_domain as domain
        from fable import g7
        case = dict(next(c for c in g7.requests({"cup"}, {"same"}, [0])), mode="M")
        cls.room = domain.conditions(case)
        cls.free = world.World(world.settings(case, cls.room))
        cls.tied = world.World(world.settings(dict(case, tied=True), cls.room))

    def lifts(self, w):
        return float(w.v.qpos[w.q["a"]][0]), float(w.v.qpos[w.q["b"]][0])

    def test_default_machine_keeps_independent_lifts(self):
        w = self.free
        qa = w.stow["a"].copy()
        qa[0] = .80
        w.set(qa, None)
        self.assertEqual(self.lifts(w), (.80, float(w.stow["b"][0])))

    def test_parked_arm_follows_the_working_arm(self):
        w = self.tied
        qa = w.stow["a"].copy()
        qa[0], qa[1] = .80, .9
        w.set(qa, None)
        self.assertEqual(self.lifts(w), (.80, .80))
        w.set(qa, w.stow["b"])
        self.assertEqual(self.lifts(w), (.80, .80))
        # The counterweight of the follower moves with it.
        self.assertAlmostEqual(float(w.v.qpos[w.weight_q["b"]]), w.weight_len - .80, places=12)
        # Both parked, or both working: nothing is overridden.
        w.set(None, None)
        self.assertEqual(self.lifts(w), (float(w.stow["a"][0]), float(w.stow["b"][0])))
        qb = w.stow["b"].copy()
        qb[0], qb[1] = 1.0, -.9
        w.set(qa, qb)
        self.assertEqual(self.lifts(w), (.80, 1.0))

    def test_program_commands_the_same_lift_to_both_drives(self):
        from fable.program import Program
        w = self.tied
        stow = np.stack([w.stow["a"], w.stow["b"]])
        for tied in (False, True):
            c = dict(w.c, tied=tied)
            prog = Program(c, w.arms, np.tile(w.b.d.velocity, (2, 1)), stow, primary="a")
            goal = w.stow["a"].copy()
            goal[0] = .85
            prog.add("Reach", 1.2, joints={"a": goal})
            prog.finish()
            gap = max(abs(prog.at(t)[1][0, 0] - prog.at(t)[1][1, 0]) for t in np.linspace(0., prog.duration, 40))
            self.assertAlmostEqual(gap, 0. if tied else w.stow["a"][0] - .85, places=9)
            self.assertTrue(prog.check["feasible"])


if __name__ == "__main__":
    unittest.main()
