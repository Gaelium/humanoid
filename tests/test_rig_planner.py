"""The compiled clearance queries against fable's own, value by value, and the switch back to Python."""
import ctypes as ct
from pathlib import Path
import sys
import unittest
from unittest import mock

import mujoco as mj
import numpy as np

from fable import exact, kin, plan, skills, world
from fable.plan import Context, relative
from rig import planner, planning


def pair_of_skills(index, block="homesone"):
    p = dict(block=block, index=index)
    a, b = planning.skill_for(p)[1], planning.skill_for(p)[1]
    how = planner.accelerate(b)
    return a, b, how


def random_rows(w, rng, n):
    """Hands thrown around the article, so that most rows have something in the band."""
    d, out = w.d, []
    centre = np.array([d["x"] + d["drive"], d["y"], d["z"] + .05])
    while len(out) < n:
        base, row = float(rng.uniform(-.1, .4)), []
        for t in "ab":
            if rng.random() < .2:
                row.append(w.stow[t])
                continue
            pose = np.r_[centre + rng.normal(size=3) * (.12, .15, .08), rng.uniform(-1.6, 1.6), rng.choice([0., .8, np.pi / 2, rng.uniform(-.3, 1.7)]), 0.]
            q, margin = kin.inverse(w.arms[t], pose, (base, 0., 0.), int(rng.choice([1, -1])))
            if margin < 0.:
                break
            row.append(q)
        else:
            out.append((base, np.stack(row)))
    return out


def random_context(w, rng, base, q):
    held = str(rng.choice(["", "a", "b", "ab"]))
    kw = dict(base=base, gaps=tuple(rng.choice([.092, .06, .03], 2).tolist()), held=held, touching=() if rng.random() < .5 else skills.SUPPORTS,
              ignore_article=bool(rng.random() < .15), closed=bool(rng.random() < .5), graze=() if rng.random() < .5 else skills.SUPPORTS)
    if w.obj_q is None:
        kw["opening"] = None if rng.random() < .3 else float(rng.uniform(0., .3))
    elif held and rng.random() < .5:
        t = held[0]
        kw["attach"] = (relative(w, t, q["ab".index(t)] + rng.normal(size=6) * .01, base),)
    elif rng.random() < .2:
        kw["article"] = tuple(np.r_[w.obj_home[:3] + rng.normal(size=3) * .02, w.obj_home[3:]].tolist())
    return Context(**kw)


class Compiled(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        why = planner.library()[2]
        if why:
            raise unittest.SkipTest(why)

    def test_box_distance(self):
        import ctypes as ct
        lib = planner.library()[0]
        f = lib.box_distance
        f.restype, f.argtypes = ct.c_double, [ct.c_void_p] * 6 + [ct.c_double]
        r = np.random.default_rng(1)
        n = 6000

        def turns(k):
            q = r.normal(size=(k, 4))
            q[: k // 6] = [1., 0., 0., 0.]                          # parallel faces: ties and degenerate edges
            q[k // 6: k // 3, 1:3] = 0.
            w, x, y, z = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
            return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z),
                             2 * (y * z - w * x), 2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], axis=1).reshape(k, 3, 3)
        pa, pb, ra, rb = r.normal(size=(n, 3)) * .05, r.normal(size=(n, 3)) * .05, turns(n), turns(n)[r.permutation(n)]
        sa, sb = r.uniform(.002, .05, (n, 3)), r.uniform(.002, .05, (n, 3))
        for limit in (np.inf, .012):
            want = exact.boxes(pa, ra, sa, pb, rb, sb, limit=limit)
            got = np.array([f(*(x[k].ctypes.data for x in (pa, ra, sa, pb, rb, sb)), limit) for k in range(n)])
            self.assertEqual(int((want != got).sum()), 0)

    def check(self, index, n=400):
        a, b, how = pair_of_skills(index)
        self.assertEqual(how, "c")
        rng = np.random.default_rng(index)
        near = 0
        for base, q in random_rows(a.w, rng, n):
            ctx = random_context(a.w, rng, base, q)
            want, got = a.p.clearance(ctx, q), b.p.clearance(ctx, q)
            self.assertEqual(want, got)
            self.assertEqual((a.w.own_pair, a.w.grasp_pair), (b.w.own_pair, b.w.grasp_pair))
            self.assertEqual(a.w.contacts(), b.w.contacts())
            np.testing.assert_array_equal(a.w.v.qpos, b.w.v.qpos)
            near += want[0] < a.w.margin
            args = (ctx.held, ctx.touching, ctx.ignore_article, bool(ctx.attach), ctx.closed, ctx.graze)
            self.assertEqual(a.w.clearance(*args), b.w.clearance(*args))
            if rng.random() < .3:
                other = q + rng.normal(size=(2, 6)) * .1
                for need in (None, .001, -1.):
                    self.assertEqual(a.p.edge(ctx, q, other, need, report=True), b.p.edge(ctx, q, other, need, report=True))
                self.assertEqual(a.p.slide(ctx, q, base, base + .05, .002), b.p.slide(ctx, q, base, base + .05, .002))
                for t in "ab":
                    i = "ab".index(t)
                    p0 = kin.forward(a.w.arms[t], q[i], (base, 0., 0.))
                    p1 = p0 + rng.normal(size=6) * (.05, .05, .03, .1, 0., 0.)
                    need = -1. if rng.random() < .5 else .002
                    x, y = (s.p.line(ctx, t, p0, p1, 1, q[1 - i], need=need) for s in (a, b))
                    self.assertEqual(x[:3], y[:3])
                    np.testing.assert_array_equal(np.array(x[3], dtype=float), np.array(y[3], dtype=float))
            self.assertEqual(a.p.calls, b.p.calls)
        self.assertGreater(near, n // 5)

    def test_mug(self):
        self.check(6)

    def test_spoon(self):
        self.check(18)

    def test_furniture(self):
        self.check(30)

    def test_handoff(self):
        self.check(42)

    def test_one_hand_shut_and_one_arriving(self):
        a, b, _ = pair_of_skills(42)
        rng = np.random.default_rng(3)
        for base, q in random_rows(a.w, rng, 40):
            ctx = Context(base=base, held="ab", closed="a", gaps=(.08, .092))
            self.assertEqual(a.p.clearance(ctx, q), b.p.clearance(ctx, q))
            self.assertEqual(a.w.contacts(), b.w.contacts())


    def test_fatal_error_of_mujoco_comes_with_its_message(self):
        """An error inside a compiled call is an exception like that of the bindings, and does not end the process."""
        _, b, _ = pair_of_skills(6)
        c, (base, q) = b.p.clearance.__self__.c, random_rows(b.w, np.random.default_rng(1), 1)[0]
        good, right = c.kinematics, b.p.clearance(Context(base=base), q)
        c.kinematics, b.w.m.opt.integrator = ct.cast(planner.library()[1].mj_step, ct.c_void_p).value, 99
        with self.assertRaisesRegex(mj.FatalError, "^mj_step: invalid integrator$"):
            b.p.clearance(Context(base=base), q)
        c.kinematics, b.w.m.opt.integrator = good, 0
        self.assertEqual(b.p.clearance(Context(base=base), q), right)


class Fallback(unittest.TestCase):
    def test_reasons(self):
        _, s = planning.skill_for(dict(block="homesone", index=6))
        with mock.patch.object(world.World, "housing", lambda self: 1.):
            self.assertIn("housing is patched", planner.accelerate(s))
        with mock.patch.object(planner, "library", lambda: (None, None, "not built")):
            self.assertEqual(planner.accelerate(s), "python: not built")
        with mock.patch.object(mj, "mj_kinematics", lambda m, v: None):
            self.assertEqual(planner.accelerate(s), "python: mujoco.mj_kinematics is patched")
        s.p.calls = 1
        self.assertIn("begun", planner.accelerate(s))
        self.assertIs(s.p.line.__func__, plan.Planner.line)


    def test_every_replaced_function_is_watched(self):
        """A trace of all that the Python planner calls for the queries that the compiled one answers."""
        called = {}

        def note(frame, event, arg):
            if event == "call" and Path(frame.f_code.co_filename).parent.name in ("robot", "fable", "cx", "rig"):
                called[frame.f_code] = frame.f_code.co_name
            elif event == "c_call" and (getattr(arg, "__module__", None) or "").startswith("mujoco"):
                called[arg] = arg.__name__
        for index in (6, 30, 42):
            s, rng = planning.skill_for(dict(block="homesone", index=index))[1], np.random.default_rng(index)
            cases = [(base, q, random_context(s.w, rng, base, q)) for base, q in random_rows(s.w, rng, 20)]
            sys.setprofile(note)
            try:
                for base, q, ctx in cases:
                    s.w.contacts()
                    s.p.edge(ctx, q, q + .01, None, report=True)
                    s.p.slide(ctx, q, base, base + .05, .002)
                    here = kin.forward(s.w.arms["a"], q[0], (base, 0., 0.))
                    s.p.line(ctx, "a", here, here + .01, 1, q[1], need=-1.)
            finally:
                sys.setprofile(None)
        known = {getattr(f, "__code__", f) for _, f, _, _ in planner.reference().rows()}
        self.assertGreater(len(called), 15)
        self.assertEqual([n for f, n in called.items() if f not in known and not n.startswith("<")], [])


if __name__ == "__main__":
    unittest.main()
