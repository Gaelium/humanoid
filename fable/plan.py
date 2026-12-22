"""Collision-aware whole-body motion planning primitives.

Everything here is kinematic: validity is decided on the planning copy of the
benchmark model (``fable.world.World``) and never reads a dynamic rollout.
"""
from dataclasses import dataclass, field, replace

import mujoco as mj
import numpy as np

from . import kin

# Metres of worst-case hand travel per unit joint motion, used as a path metric.
WEIGHT = np.array([1., .90, .53, .19, .19, .10])


@dataclass(frozen=True)
class Context:
    """Everything except the 12 arm joints that fixes a kinematic configuration."""
    base: float = 0.
    gaps: tuple = (.092, .092)
    held: str = ""                    # arms whose tips may touch the handle
    attach: tuple = ()                # ((tag, p_rel(3), R_rel(3,3)),) article rigidly carried by a TCP
    article: tuple = ()               # explicit free pose (7,) of a released article, else home
    opening: float | None = None      # furniture joint value
    touching: tuple = ()              # geom-name pairs allowed in contact
    ignore_article: bool = False
    closed: bool = False              # holding fingers are shut on the handle
    graze: tuple = ()                 # support geoms the holding fingers may nearly touch

    def moved(self, **kw):
        return replace(self, **kw)


def quat(R):
    q = np.empty(4)
    mj.mju_mat2Quat(q, np.ascontiguousarray(R).ravel())
    return q


def relative(world, tag, q, base=0., article_pose=None):
    """Article pose in the TCP frame of ``tag`` for joint values ``q`` (article at home unless given)."""
    arm = world.arms[tag]
    pose = kin.forward(arm, q, (base, 0., 0.))
    R = kin.hand_axes(pose)
    if article_pose is None:
        article_pose = world.obj_home
    p = np.asarray(article_pose[:3])
    Ro = np.empty(9)
    mj.mju_quat2Mat(Ro, np.asarray(article_pose[3:7], dtype=float))
    return (tag, tuple(R.T @ (p - pose[:3])), tuple(map(tuple, R.T @ Ro.reshape(3, 3))))


class Planner:
    def __init__(self, world, need=.008, housing=.006, seed=0, resolution=.015, own=.004, grasp=.002):
        self.w = world
        self.need = need
        self.house = housing
        self.own = own        # robot against robot
        self.grasp = grasp    # holding hand (not its tips) against the article
        self.rng = np.random.default_rng(seed)
        self.resolution = resolution
        self.low = np.stack([world.arms[t].lower for t in "ab"])
        self.high = np.stack([world.arms[t].upper for t in "ab"])
        self.calls = 0

    # --- single configurations -------------------------------------------
    def apply(self, ctx, q):
        w = self.w
        article = None
        if ctx.attach:
            tag, p_rel, R_rel = ctx.attach[0]
            pose = kin.forward(w.arms[tag], q["ab".index(tag)], (ctx.base, 0., 0.))
            R = kin.hand_axes(pose)
            article = np.r_[pose[:3] + R @ np.asarray(p_rel), quat(R @ np.asarray(R_rel))]
        elif ctx.article:
            article = np.asarray(ctx.article)
        w.set(q[0], q[1], (ctx.base, 0., 0.), ctx.gaps, article, ctx.opening)

    def clearance(self, ctx, q, with_housing=True):
        """Room clearance (m, capped at the world margin), witness pair and a pass flag
        for the fixed limits on self clearance, grasp clearance and the scored housing gap."""
        self.calls += 1
        self.apply(ctx, q)
        room, own, grasp, pair = self.w.clearance(ctx.held, ctx.touching, ctx.ignore_article, bool(ctx.attach),
                                                   ctx.closed, ctx.graze)
        fixed = own >= self.own and grasp >= self.grasp
        if fixed and with_housing and self.w.housing() < self.house:
            fixed, pair = False, ("housing", "housing")
        elif not fixed:
            pair = (("self", *(self.w.own_pair or ("self", "self"))) if own < self.own
                    else ("grasp", *(self.w.grasp_pair or ("hand", "article"))))
        return room, pair, fixed

    def grasp_fits(self, tag, tcp, gap, limit=None):
        """Hand-against-article clearance of an open hand at a grip pose, ignoring the room.

        The base is slid along x to put the pose in easy reach; only the relative
        geometry of the hand and the resting article matters. Returns metres.
        """
        w = self.w
        arm = w.arms[tag]
        i = "ab".index(tag)
        best = None
        for back in (.50, .40, .60, .30):
            base = (tcp[0] - back - .155 * np.cos(tcp[4]) * np.cos(tcp[3]), 0., 0.)
            for branch in (1, -1):
                q, margin = kin.inverse(arm, tcp, base, branch)
                if margin >= 0.:
                    best = (q, base)
                    break
            if best:
                break
        if best is None:
            return -1.
        q, base = best
        pair = [w.stow["a"], w.stow["b"]]
        pair[i] = q
        gaps = [.092, .092]
        gaps[i] = gap
        w.set(pair[0], pair[1], base, tuple(gaps))
        self.calls += 1
        return w.clearance(held=tag)[2]

    def within(self, q, slack=1e-9):
        return bool(np.all(q >= self.low - slack) and np.all(q <= self.high + slack))

    def ok(self, ctx, q, need=None):
        if not self.within(q):
            return False
        c, _, fixed = self.clearance(ctx, q)
        return fixed and c >= (self.need if need is None else need)

    # --- straight joint-space edges --------------------------------------
    def steps(self, q0, q1):
        return max(1, int(np.ceil(np.max(np.abs(q1 - q0) * WEIGHT) / self.resolution)))

    def edge(self, ctx, q0, q1, need=None, report=False):
        """Check the open-closed straight edge (q0, q1]. Bisection order finds failures early."""
        n = self.steps(q0, q1)
        order = sorted(range(1, n + 1), key=lambda i: -(((i * 0x9E3779B1) & 0xFFFF)))
        worst = self.w.margin
        for i in ([n] + [i for i in order if i != n]):
            q = q0 + (q1 - q0) * (i / n)
            if not self.within(q):
                return (False, -1., None) if report else False
            c, pair, fixed = self.clearance(ctx, q)
            if not fixed or c < (self.need if need is None else need):
                return (False, c if fixed else -1., pair) if report else False
            worst = min(worst, c)
        return (True, worst, None) if report else True

    def slide(self, ctx, q, base0, base1, need=None, step=.006):
        """Clearance of a pure base move from ``base0`` to ``base1`` with the joints held at ``q``."""
        need = self.need if need is None else need
        worst = self.w.margin
        for b in np.linspace(base0, base1, max(2, int(np.ceil(abs(base1 - base0) / step)) + 1)):
            c, pair, fixed = self.clearance(ctx.moved(base=float(b)), q)
            if not fixed or c < need:
                return False, float(c if fixed else -1.), pair
            worst = min(worst, c)
        return True, float(worst), None

    # --- straight TCP lines ----------------------------------------------
    def line(self, ctx, tag, pose0, pose1, branch, q_other, need=None, step=.006, base1=None):
        """Dense check of a straight world TCP line with one elbow branch.

        Returns ``(ok, clearance, witness, q_end)``. ``ctx.base`` may slide to ``base1``.
        """
        arm = self.w.arms[tag]
        i = "ab".index(tag)
        pose0, pose1 = np.asarray(pose0, float), np.asarray(pose1, float).copy()
        delta = pose1 - pose0
        delta[3] = kin.wrap(delta[3])
        base1 = ctx.base if base1 is None else base1
        travel = max(np.linalg.norm(delta[:3]), .16 * np.abs(delta[3:]).max(), abs(base1 - ctx.base))
        n = max(2, int(np.ceil(travel / step)))
        s = np.linspace(0., 1., n + 1)
        bases = ctx.base + s * (base1 - ctx.base)
        q = np.empty((n + 1, 6))
        margin = np.empty(n + 1)
        for j in range(n + 1):
            q[j], margin[j] = kin.inverse(arm, pose0 + s[j] * delta, (bases[j], 0., 0.), branch)
        if margin.min() < 0.:
            return False, float(margin.min()), ("reach", AXES_NOTE), None
        q[:, 3] = q[0, 3] + np.unwrap(q[:, 3] - q[0, 3])
        if np.abs(np.diff(q, axis=0) * WEIGHT).max() > 4. * step + .02:
            return False, -1., ("branch", "jump"), None
        need = self.need if need is None else need
        worst = self.w.margin
        for j in range(n + 1):
            pair_q = [None, None]
            pair_q[i] = q[j]
            pair_q[1 - i] = q_other
            c, pair, fixed = self.clearance(ctx.moved(base=float(bases[j])), np.stack(pair_q))
            if not fixed or c < need:
                return False, float(c if fixed else -1.), pair, None
            worst = min(worst, c)
        return True, float(worst), None, q[-1]

    # --- sampling-based joint planning -----------------------------------
    def connect(self, ctx, q0, q1, tags="a", budget=2500, need=None, step=.12, lift_band=.30):
        """Path of (2, 6) waypoints from q0 to q1 moving only the arms in ``tags``.

        Tries the straight edge, then a few structured detours, then RRT-Connect.
        Returns a list of waypoints including both ends, or None.
        """
        need = self.need if need is None else need
        if not (self.ok(ctx, q0, need) and self.ok(ctx, q1, need)):
            return None
        if self.edge(ctx, q0, q1, need):
            return [q0, q1]
        idx = ["ab".index(t) for t in tags]
        for way in self.detours(q0, q1, idx):
            pts = [q0, *way, q1]
            if not all(self.within(q) and self.ok(ctx, q, need) for q in way):
                continue
            if all(self.edge(ctx, a, b, need) for a, b in zip(pts, pts[1:])):
                return self.shortcut(ctx, pts, need, tries=12)
        lo, hi = self.low.copy(), self.high.copy()
        for i in idx:
            z = sorted((q0[i, 0], q1[i, 0]))
            lo[i, 0] = max(lo[i, 0], z[0] - lift_band)
            hi[i, 0] = min(hi[i, 0], z[1] + lift_band)
            for j in (4, 5):
                a = sorted((q0[i, j], q1[i, j]))
                lo[i, j] = max(lo[i, j], a[0] - .35)
                hi[i, j] = min(hi[i, j], a[1] + .35)
        start, goal = [(q0, None)], [(q1, None)]
        calls0 = self.calls

        def sample():
            q = q0.copy()
            for i in idx:
                q[i] = self.rng.uniform(lo[i], hi[i])
            return q

        def nearest(tree, q):
            d = [np.max(np.abs(n[0] - q) * WEIGHT) for n in tree]
            return int(np.argmin(d))

        def extend(tree, target, greedy):
            j = nearest(tree, target)
            while True:
                cur = tree[j][0]
                delta = target - cur
                dist = np.max(np.abs(delta) * WEIGHT)
                if dist < 1e-9:
                    return j, True
                new = target if dist <= step else cur + delta * (step / dist)
                if not self.edge(ctx, cur, new, need):
                    return j, False
                tree.append((new, j))
                j = len(tree) - 1
                if dist <= step:
                    return j, True
                if not greedy:
                    return j, False

        a, b = start, goal
        while self.calls - calls0 < budget:
            j, _ = extend(a, sample(), False)
            k, met = extend(b, a[j][0], True)
            if met:
                def trace(tree, n):
                    out = []
                    while n is not None:
                        out.append(tree[n][0])
                        n = tree[n][1]
                    return out
                left, right = trace(a, j), trace(b, k)
                if a is goal:
                    left, right = right, left
                return self.shortcut(ctx, left[::-1] + right[1:], need)
            a, b = b, a
        return None

    def detours(self, q0, q1, idx):
        """Cheap structured candidates: reorder lift, planar and wrist motion, then the
        same orders through an intermediate carriage height (re-orient the hand high or
        low in the open, then go to the goal height)."""
        out = []
        orders = (((0,), (1, 2, 3), (4, 5)), ((1, 2, 3), (0,), (4, 5)), ((4, 5), (0,), (1, 2, 3)),
                  ((0, 4, 5), (1, 2, 3)), ((1, 2, 3), (0, 4, 5)))
        for order in orders:
            q = q0.copy()
            way = []
            for group in order[:-1]:
                q = q.copy()
                for i in idx:
                    q[i, list(group)] = q1[i, list(group)]
                way.append(q)
            out.append(way)
        i0 = idx[0]
        ends = sorted((q0[i0, 0], q1[i0, 0]))
        top = self.high[i0, 0] - .002
        heights = [*np.arange(ends[1] + .02, top, .02), top, *(ends[0] - .04 * n for n in range(1, 5))]
        for z in heights:
            if not self.low[i0, 0] <= z <= self.high[i0, 0]:
                continue
            for first, second in (((4, 5), (1, 2, 3)), ((1, 2, 3), (4, 5)), ((3, 4, 5), (1, 2)), ((1, 2), (3, 4, 5))):
                # Both groups at height z, or the second one after returning to the goal height.
                for order in ((first, second), (first, (0,), second)):
                    q = q0.copy()
                    for i in idx:
                        q[i, 0] = z
                    way = [q]
                    for group in order:
                        q = q.copy()
                        for i in idx:
                            q[i, list(group)] = q1[i, list(group)]
                        way.append(q)
                    out.append(way)
        return out

    def shortcut(self, ctx, path, need=None, tries=40):
        path = list(path)
        for _ in range(tries):
            if len(path) <= 2:
                break
            i, j = sorted(self.rng.choice(len(path), 2, replace=False))
            if j - i < 2:
                continue
            if self.edge(ctx, path[i], path[j], need):
                path[i + 1:j] = []
        return path


AXES_NOTE = "ik"
