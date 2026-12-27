"""Fable's planner with its clearance queries compiled: ``accelerate(skill)`` on a fresh skill, before ``plan()``.

The search, its order, its random numbers and its counts of queries stay those of fable/plan.py and fable/skills*.py, so the
same program or the same refusal comes out, bit for bit. What changes is how a query is answered: rig/planner.c measures a
whole line, edge or slide in one call, and only the pairs that a rule reads and that could be the nearest. For the
single-arm pick and place, cx/motion.py's stacked inverse kinematics and reuse of repeated lines is used as well.

``accelerate`` returns what it did as text, "c" or "python: <reason>". Anything not covered keeps the Python code: worlds other
than fable's World and HandWorld (for bowl, plate and bin, which measure boxes in another way, only MuJoCo's unused box
measurements are left out), a shared carriage, patched methods, or a processor on which numpy multiplies matrices in another order.
``python -m rig.planning`` compares the two on real requests.
"""
import ctypes as ct
from functools import lru_cache

import mujoco as mj
import numpy as np

from fable import exact, kin, plan, skills, skills_bimanual, skills_handoff, world
from robot import bridge
from robot.package import Clearance

from . import native
from .reference import Reference

I, D, P = ct.c_int, ct.c_double, ct.c_void_p
TWO = "c: two hands"                                # what ``pair`` says when it did it
FATAL = -2                                          # MuJoCo gave up in the call, as in rig/planner.c


@lru_cache(None)
def reference():
    """The functions this file repeats or relies on. After a patch of one of them the Python planner stays."""
    return Reference(
        "rig/planner.c", (world.World, "contacts set clearance housing"), (skills_handoff.HandWorld, "clearance"), (exact, "boxes"),
        (plan.Planner, "apply clearance within ok steps edge slide line connect detours shortcut"), (plan.Context, "moved"), (plan, "quat"),
        (kin, "inverse forward hand_axes wrap to_base to_world"), (skills.PickPlace, "offsets standoffs"),
        (skills_bimanual.ExactWorld, "pairs near_boxes exact clearance"), (bridge.Sweep, "observe"), (Clearance, "observe"),
        (mj, "mj_kinematics mj_collision mju_mat2Quat"))


def fields(*groups):
    return [(n, kind) for kind, names in groups for n in names.split()]


class CWorld(ct.Structure):
    _fields_ = [*fields((P, "m d kinematics narrow quat first second size hfirst hsecond ha hb robot article ground handle "
                            "finger hand tip builtin letter side"), (I, "ngeom npair nother nhouse base object opening floor")),
                ("arm", I * 6 * 2), ("pad", I * 2 * 2), ("weight", I * 2),
                *fields((D, "base_z weight_len margin tips graze enter"), (D * 7, "home"), (D * 3 * 256, "half"))]


class CRules(ct.Structure):
    _fields_ = fields((P, "touching graze"), (I, "held ignore carried closed housing attached placed"), (D, "own grasp house need"),
                      (D * 2, "gaps"), (D, "opening"), (D * 7, "article"), (D * 3, "p_rel"), (D * 9, "r_rel"))


class CAnswer(ct.Structure):
    _fields_ = fields((D, "room own grasp worst"), (I * 2, "pair own_pair grasp_pair"), (I, "why done"), (I * 3, "order"))


def same_products(lib, n=400):
    """Does numpy round matrix products as rig/planner.c does? Every case the planner uses, bit for bit."""
    r = np.random.default_rng(0)
    a, b, v = r.normal(size=(n, 3, 3)), r.normal(size=(n, 3, 3)), r.normal(size=(n, 3))
    out = np.empty((n, 33))
    for k in range(n):
        lib.products(a[k].ctypes.data, b[k].ctypes.data, v[k].ctypes.data, out[k].ctypes.data)
    at, bt = np.swapaxes(a, 1, 2), np.swapaxes(b, 1, 2)
    want = [at @ b, a @ bt, a @ b, a @ v[:, :, None], at @ v[:, :, None]]
    also = [np.stack([x[k] @ y[k] for k in range(n)]) for x, y in ((a, b), (a, v))]
    return (np.array_equal(out, np.concatenate([x.reshape(n, -1) for x in want], axis=1))
            and np.array_equal(out[:, 30:], (v[:, None, :] @ a)[:, 0])
            and np.array_equal(out[:, 18:27], also[0].reshape(n, 9)) and np.array_equal(out[:, 27:30], also[1]))


def library():
    """-> (compiled queries, MuJoCo library, None) or (None, None, reason)."""
    lib, physics, why = native.opened("planner")
    return (None, None, why) if why else prepared(lib, physics)


@lru_cache(None)
def prepared(lib, physics):
    if [lib.layout(n) for n in range(4)] != [mj.mj_version(), *map(ct.sizeof, (CWorld, CRules, CAnswer))]:
        return None, None, "rig/planner.c was built for another MuJoCo or layout"
    lib.products.argtypes = [P] * 4
    lib.run.argtypes = [P, P, I, P, P, P, P]
    lib.query.argtypes = [P, P, P]
    lib.contacts.argtypes = [P, I, P, P]
    if not same_products(lib):
        return None, None, "numpy rounds matrix products differently on this processor"
    return lib, physics, None


def plain(m):
    """Does this model leave the choice of pairs to bodies alone: one collision group, no listed or excluded pairs, no gaps?"""
    live = m.geom_contype > 0
    return (np.all(m.geom_contype[live] == 1) and np.all(m.geom_conaffinity[live] == 1) and not m.geom_conaffinity[~live].any()
            and not (m.npair or m.nexclude or m.nflex or m.opt.disableflags or m.geom_gap.any()))


def other_pairs(m):
    """Pairs that are not box against box, in the order in which mj_collision lists them: by the two bodies, then by the two
    geoms with the lower type first. It never tests bodies welded together or parent against child."""
    live, box = m.geom_contype > 0, m.geom_type == int(mj.mjtGeom.mjGEOM_BOX)
    weld = m.body_weldid
    up = weld[m.body_parentid[weld]]
    geoms = [np.flatnonzero((m.geom_bodyid == b) & live) for b in range(m.nbody)]
    out = []
    for b1 in range(m.nbody):
        for b2 in range(b1 + 1, m.nbody):
            w1, w2 = weld[b1], weld[b2]
            if w1 != w2 and not (w1 and w2 and (w1 == up[w2] or w2 == up[w1])):
                pairs = [(g1, g2) for g1 in geoms[b1] for g2 in geoms[b2] if not (box[g1] and box[g2])]
                out += sorted((g1, g2) if m.geom_type[g1] <= m.geom_type[g2] else (g2, g1) for g1, g2 in pairs)
    return np.array(out, dtype=np.int32).reshape(-1, 2)


def enclosing(m):
    """Half sizes of a box round every geom, along its own axes."""
    kind, size, G = m.geom_type, m.geom_size.copy(), mj.mjtGeom
    for g in range(m.ngeom):
        r, h, _ = size[g]
        if kind[g] == int(G.mjGEOM_SPHERE):
            size[g] = r
        elif kind[g] in (int(G.mjGEOM_CYLINDER), int(G.mjGEOM_CAPSULE)):
            size[g] = r, r, h + (r if kind[g] == int(G.mjGEOM_CAPSULE) else 0.)
        elif kind[g] != int(G.mjGEOM_BOX):
            size[g] = 1e9
    return size


def skip_boxes(m):
    """MuJoCo stops measuring box against box, which ExactWorld measures itself and drops from MuJoCo's answer."""
    if not plain(m):
        return False
    box = (m.geom_type == int(mj.mjtGeom.mjGEOM_BOX)) & (m.geom_contype > 0)
    m.geom_conaffinity[box] = 0
    for body in range(m.nbody):
        mine = m.geom_bodyid == body
        m.body_conaffinity[body] = np.bitwise_or.reduce(m.geom_conaffinity[mine], initial=0)
    return True


class Queries:
    """The compiled side of one World and its Planner."""

    def __init__(self, p, lib, physics):
        self.p, self.w, self.lib = p, p.w, lib
        w, m, v = p.w, p.w.m, p.w.v
        n = m.ngeom
        letter = np.array([ord(x[:1]) if x else 0 for x in w.names], dtype=np.int8)
        side = np.array([{"": 0, "l": 1, "r": 2}.get(x[1:2], -1) for x in w.names], dtype=np.int8)
        builtin = np.zeros((n, n), np.uint8)
        for a, b in w.builtin:
            builtin[a, b] = builtin[b, a] = 1

        def ints(x):
            return np.ascontiguousarray(x, dtype=np.int32)

        def flags(x):
            return np.ascontiguousarray(x, dtype=np.uint8)
        bounds = w.sweep.bounds if w.sweep is not None else None
        others = other_pairs(m)
        self.keep = keep = dict(
            first=ints(np.r_[w.box_a, others[:, 0]]), second=ints(np.r_[w.box_b, others[:, 1]]), size=np.ascontiguousarray(enclosing(m)), robot=flags(w.robot), article=flags(w.article), ground=flags(w.ground), handle=flags(w.handle),
            builtin=builtin, letter=letter, side=side,
            **{k: flags(np.stack([getattr(w, k)[t] for t in "ab"])) for k in ("finger", "hand", "tip")})
        if bounds is not None:
            keep.update(hfirst=ints(bounds.ids[0]), hsecond=ints(bounds.ids[1]), ha=np.ascontiguousarray(bounds.ha), hb=np.ascontiguousarray(bounds.hb))
        self.c = c = CWorld(m=m._address, d=v._address, ngeom=n, npair=len(w.box_a), nother=len(others), nhouse=0 if bounds is None else len(bounds.ha),
                            base=w.base_q, object=-1 if w.obj_q is None else w.obj_q, opening=-1 if w.open_q is None else w.open_q, floor=w.floor,
                            base_z=w.base_z, weight_len=w.weight_len, margin=w.margin, tips=world.GRASP, graze=world.GRAZE, enter=world.ENTER,
                            **{k: ct.cast(getattr(physics, f), P).value for k, f in (("kinematics", "mj_kinematics"), ("quat", "mju_mat2Quat"))},
                            narrow=ct.addressof(P.in_dll(physics, "mjCOLLISIONFUNC")),
                            **{k: x.ctypes.data for k, x in keep.items()})
        for i, t in enumerate("ab"):
            c.arm[i][:], c.pad[i][:], c.weight[i] = w.q[t].tolist(), w.pad_q[t].tolist(), int(w.weight_q[t])
        if w.obj_q is not None:
            c.home[:] = w.obj_home.tolist()
        self.at, self.answer = ct.addressof(c), CAnswer()
        self.out = ct.addressof(self.answer)
        self.rules, self.masks = {}, {}
        self.pairs, self.dist = np.empty((4096, 2), np.int32), np.empty(4096)

    # --- rules --------------------------------------------------------------------------------
    def mask(self, names):
        key = names if isinstance(names, str) else tuple(names)
        if key not in self.masks:
            self.masks[key] = np.array([n in names for n in self.w.names], dtype=np.uint8)
        return self.masks[key].ctypes.data

    def closed(self, held, closed):
        """As skills_handoff.HandWorld: a string names the shut hands. None when open and shut hands hold together."""
        if type(self.w) is world.World or not isinstance(closed, str):
            return bool(closed)
        arriving = "".join(t for t in held if t not in closed)
        return not arriving if not arriving or arriving == held else None

    def make(self, held, touching, ignore, carried, closed, graze):
        shut = self.closed(held, closed)
        if shut is None:
            return None
        return CRules(touching=self.mask(touching), graze=self.mask(graze) if graze else None, held=("a" in held) + 2 * ("b" in held),
                      ignore=bool(ignore), carried=bool(carried), closed=shut)

    def rule(self, ctx, housing, need):
        """The structure for a context, whatever its base position. None when only Python knows the case."""
        key = (ctx.gaps, ctx.held, ctx.attach, ctx.article, ctx.opening, ctx.touching, ctx.ignore_article, ctx.closed, ctx.graze, housing, need)
        if key in self.rules:
            return self.rules[key]
        p, r = self.p, self.make(ctx.held, ctx.touching, ctx.ignore_article, bool(ctx.attach), ctx.closed, ctx.graze)
        if r is not None:
            r.housing, r.own, r.grasp, r.house, r.need = housing, p.own, p.grasp, p.house, need
            r.gaps[:], r.opening = ctx.gaps, 0. if ctx.opening is None else ctx.opening
            if ctx.attach:
                _, p_rel, R_rel = ctx.attach[0]
                r.attached, r.p_rel[:], r.r_rel[:] = 1, p_rel, np.asarray(R_rel, dtype=float).ravel().tolist()
            elif ctx.article:
                r.placed, r.article[:] = 1, ctx.article
        if len(self.rules) > 4096:
            self.rules.clear()
        self.rules[key] = r
        return r

    # --- answers ------------------------------------------------------------------------------
    def names(self, pair, robot_first=False):
        a, b = pair
        if a < 0:
            return None
        if robot_first and not self.w.robot[a]:
            a, b = b, a
        return self.w.names[a], self.w.names[b]

    def read(self):
        a, w = self.answer, self.w
        w.own_pair, w.grasp_pair = self.names(a.own_pair), self.names(a.grasp_pair, True)
        return a.room, a.own, a.grasp, self.names(a.pair)

    def world_clearance(self, held="", touching=(), ignore_article=False, carried=False, closed=False, graze=()):
        r = self.make(held, touching, ignore_article, carried, closed, graze)
        if r is None:
            try:
                return type(self.w).clearance(self.w, held, touching, ignore_article, carried, closed, graze)
            finally:
                self.w.contacts = self.contacts     # HandWorld shadows this for its two passes and then removes it
        self.w.checks += 1
        if self.lib.query(self.at, ct.addressof(r), self.out) == FATAL:
            raise native.fatal(self.lib)
        return self.read()

    def contacts(self):
        n = self.lib.contacts(self.at, len(self.dist), self.pairs.ctypes.data, self.dist.ctypes.data)
        if n == FATAL:
            raise native.fatal(self.lib)
        if n < 0:
            raise RuntimeError("More pairs in the band than room for them")
        return list(zip(self.pairs[:n, 0].tolist(), self.pairs[:n, 1].tolist(), self.dist[:n].tolist()))

    def run(self, ctx, q, bases, need, housing=True):
        """Planner.clearance on each row (n, 2, 6) until one is not clear enough.
        -> (all clear, room of the last row, its witness, its pass flag, smallest room of all rows)."""
        r = self.rule(ctx, housing, need)
        if r is None:
            return None
        q, bases, frames = np.ascontiguousarray(q, dtype=float), np.ascontiguousarray(bases, dtype=float), None
        if ctx.attach:
            i = "ab".index(ctx.attach[0][0])
            pose = kin.forward(self.w.arms["ab"[i]], q[:, i], (bases, 0., 0.))
            frames = np.concatenate([pose[:, :3], kin.hand_axes(pose).reshape(-1, 9)], axis=1)
        ok = self.lib.run(self.at, ct.addressof(r), len(q), q.ctypes.data, bases.ctypes.data, None if frames is None else frames.ctypes.data, self.out)
        if ok == FATAL:
            raise native.fatal(self.lib)
        a = self.answer
        self.p.calls += a.done
        self.w.checks += a.done
        if ok < 0:
            raise ValueError("Invalid transform")
        room, own, grasp, pair = self.read()
        if a.why == 1:
            pair = ("self", *(self.w.own_pair or ("self", "self")))
        elif a.why == 2:
            pair = ("grasp", *(self.w.grasp_pair or ("hand", "article")))
        elif a.why == 3:
            pair = ("housing", "housing")
        return bool(ok), room, pair, a.why == 0, a.worst

    def clearance(self, ctx, q, with_housing=True):
        out = self.run(ctx, np.asarray(q, dtype=float)[None], [ctx.base], -np.inf, with_housing)
        return plan.Planner.clearance(self.p, ctx, q, with_housing) if out is None else out[1:4]

    def edge(self, ctx, q0, q1, need=None, report=False):
        p, least = self.p, self.p.need if need is None else need
        n = p.steps(q0, q1)
        order = [n] + [i for i in sorted(range(1, n + 1), key=lambda i: -(((i * 0x9E3779B1) & 0xFFFF))) if i != n]
        q = q0 + (q1 - q0) * (np.array(order) / n)[:, None, None]
        inside = np.all((q >= p.low - 1e-9) & (q <= p.high + 1e-9), axis=(1, 2))
        k = n if inside.all() else int(np.argmin(inside))       # rows before the first one outside the joint limits
        worst = self.w.margin
        if k:
            out = self.run(ctx, q[:k], np.full(k, ctx.base), least)
            if out is None:
                return plan.Planner.edge(p, ctx, q0, q1, need, report)
            ok, c, pair, fixed, worst = out
            if not ok:
                return (False, c if fixed else -1., pair) if report else False
        if k < n:
            return (False, -1., None) if report else False
        return (True, worst, None) if report else True

    def slide(self, ctx, q, base0, base1, need=None, step=.006):
        bases = np.linspace(base0, base1, max(2, int(np.ceil(abs(base1 - base0) / step)) + 1))
        out = self.run(ctx, np.broadcast_to(q, (len(bases), 2, 6)), bases, self.p.need if need is None else need)
        if out is None:
            return plan.Planner.slide(self.p, ctx, q, base0, base1, need, step)
        ok, c, pair, fixed, worst = out
        return (True, float(worst), None) if ok else (False, float(c if fixed else -1.), pair)

    def line(self, ctx, tag, pose0, pose1, branch, q_other, need=None, step=.006, base1=None):
        from cx.motion import stations
        need = self.p.need if need is None else need
        bases, q, margin = stations(kin, self.w.arms[tag], pose0, pose1, ctx.base, ctx.base if base1 is None else base1, branch, step)
        if margin < 0.:
            return False, margin, ("reach", plan.AXES_NOTE), None
        q[:, 3] = q[0, 3] + np.unwrap(q[:, 3] - q[0, 3])
        if np.abs(np.diff(q, axis=0) * plan.WEIGHT).max() > 4. * step + .02:
            return False, -1., ("branch", "jump"), None
        i = "ab".index(tag)
        rows = np.empty((len(q), 2, 6))
        rows[:, i], rows[:, 1 - i] = q, q_other
        out = self.run(ctx, rows, bases, need)
        if out is None:
            return plan.Planner.line(self.p, ctx, tag, pose0, pose1, branch, q_other, need, step, base1)
        ok, c, pair, fixed, worst = out
        return (True, float(worst), None, q[-1]) if ok else (False, float(c if fixed else -1.), pair, None)


class Lines:
    """cx/motion.py's reuse for the single-arm pick and place, over compiled lines. Its conditions apply: one static scene per
    skill, and nobody reads the scratch state after a query."""

    def __init__(self, skill, queries):
        from cx import motion

        class Reuse(motion.StaticChecks):
            def compute(self, ctx, tag, pose0, pose1, branch, other, target, step, end):
                ok, value, why, q = queries.line(ctx, tag, pose0, pose1, branch, other, target, step, end)
                return ok, value, why, None if q is None else q.copy()
        point = skill.p.clearance
        self.checks = Reuse(skill, kin, plan)
        skill.p.clearance = point               # one point costs less to measure than to look up


def why_not(skill):
    if why := reference().why():
        return why
    p = getattr(skill, "p", None)
    w = getattr(p, "w", None)
    if type(p) is not plan.Planner or w is not getattr(skill, "w", None):
        return "another planner"
    if any(callable(vars(x).get(n)) for x in (p, w) for n in "apply clearance edge slide line ok connect contacts set housing pairs".split()):
        return "the planner is patched"
    if p.calls:
        return "the search has begun"
    if w.tied:
        return "shared carriage"
    if w.m.nmesh and np.any(w.m.geom_contype[w.m.geom_type == int(mj.mjtGeom.mjGEOM_MESH)]):
        return "mesh collisions"
    return None


def pair(skill):
    """``accelerate`` for two hands on a bowl, plate or bin with everything compiled. -> TWO or "python: <reason>".

    ExactWorld measures boxes by separating axes and refines with mj_geomDistance; the World of the other tasks measures the same distances in closed form (fable/exact.py), and that is what
    rig/planner.c knows. Both are exact for boxes that stand apart, so the same questions get the same answers up to rounding, but not bit for bit: a program can differ, so this is for callers
    who ask for it (the switch unfold in score/controllers.py). The hands' fit on the wall stays with ExactWorld."""
    lib, physics, why = library()
    why = why or why_not(skill)
    if why:
        return "python: " + why
    if type(skill.w) is not skills_bimanual.ExactWorld:
        return f"python: {type(skill.w).__name__}"
    w = world.World(skill.c, skill.w.margin)
    if w.m.ngeom > 256 or (w.sweep is not None and w.sweep.bounds is None) or not plain(w.m):
        return "python: other model"
    p = skill.p
    p.w = w
    skill.queries = q = Queries(p, lib, physics)
    w.clearance, w.contacts = q.world_clearance, q.contacts
    p.clearance, p.edge, p.slide, p.line = q.clearance, q.edge, q.slide, q.line
    return TWO


def accelerate(skill):
    """-> "c", "c: boxes only" or "python: <reason>"."""
    lib, physics, why = library()
    why = why or why_not(skill)
    if why:
        return "python: " + why
    p, w = skill.p, skill.w
    if type(w) not in (world.World, skills_handoff.HandWorld):
        if type(w) is skills_bimanual.ExactWorld and skip_boxes(w.m):
            return "c: boxes only"
        return f"python: {type(w).__name__}"
    unnamed = [n for n, r, live in zip(w.names, w.robot, w.m.geom_contype) if r and live and not n]
    if unnamed or w.m.ngeom > 256 or (w.sweep is not None and w.sweep.bounds is None) or not plain(w.m):
        return "python: other model"
    q = Queries(p, lib, physics)
    skill.queries = q
    w.clearance, w.contacts = q.world_clearance, q.contacts
    p.clearance, p.edge, p.slide, p.line = q.clearance, q.edge, q.slide, q.line
    if type(skill) is skills.PickPlace:
        skill.lines = Lines(skill, q)
    return "c"
