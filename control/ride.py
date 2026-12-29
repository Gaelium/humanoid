"""Carry with the whole robot where one arm finds no plan: along the joints, over to the other elbow, and with the base driving while the hand holds the article.

Every other planner here takes the article from one stop with one elbow and along straight lines of the hand. Out of a basin and into a rack beside it no such line stays in reach. The arm of
this body is a lift with a flat shoulder, elbow and yaw joint, and the wrist's pitch and roll stand for themselves. So a path along lift, shoulder, elbow, yaw and base keeps the article exactly
upright, whatever it does to the elbow. The stop is measured when the first hand closes (robot/home.py), and a robot on wheels may drive with something in its hand.

Asked last, so no request that plans today changes. The gaps are the usual ones. Off by default (the planner switch ride, score/controllers.py).
"""
from math import hypot, pi

import numpy as np

from fable import kin, skills
from fable.plan import Context, relative
from fable.program import Program
from fable.skills import FLOOR, SUPPORTS
from robot import home_domain as domain

from . import wide
from .core import CHECK, COMPILED, SETUP, search_s

DRAWS, REFINED, TRIED, CHECKS = 12000, 18000, 1500, 360000     # as in control/wide.py
WEIGHT = np.array([1., .90, .53, .19, 1.])      # m of hand travel for one unit of lift, shoulder, elbow, yaw and base, as in fable/plan.py
FINE, STEP, BUDGET = .015, .12, 2500            # m between checks, m of one branch of the search, checks for one path
UPS, DOWNS = (.012, .006, .030, .058), (.016, .030, .008, .058)     # m straight up after the grip and straight down onto the place
SAME = .35                                      # share of the poses that keep their stop, and of those that keep their elbow
SPEED = .30                                     # m/s, highest speed of the hand with the article


class Search(wide.Search):
    def draw(self):
        z, r = super().draw(), self.rng
        return dict(z, branch2=z["branch"] if r.uniform() < SAME else -z["branch"], shift2=z["shift"] if r.uniform() < SAME else float(r.uniform(*self.stops)))

    def near(self, z, s):
        out = super().near(z, s)
        return dict(out, shift2=out["shift"] if z["shift2"] == z["shift"] else float(np.clip(z["shift2"] + s * self.rng.normal(0, .06), *self.stops)))

    @staticmethod
    def kind(z):
        return (*wide.Search.kind(z), z["branch2"], round(z["shift2"] / .1))

    def value(self, z):
        """As in control/wide.py, with a stop and an elbow of its own at the goal."""
        w = self.w
        tcp, width = self.grasp(z)
        goal, theta = self.goal + [z["gx"], z["gy"], 0.], self.theta + z["turn"]
        i, gap = "ab".index(z["tag"]), min(.104, width + .026)
        gaps = (gap, .092) if i == 0 else (.092, gap)
        ends = []
        for pose, shift, branch in ((tcp, z["shift"], z["branch"]), (skills.moved_grasp(tcp, self.origin, goal, theta), z["shift2"], z["branch2"])):
            base = self.d["drive"] + shift, 0., 0.
            q, margin = kin.inverse(w.arms[z["tag"]], pose, base, branch)
            if margin < 0.:
                return -1. + max(-1., float(margin))
            ends.append((q, base))
        out = self.stands(goal, theta)
        for (q, base), article in zip(ends, (None, skills.article_pose_at(w, goal, theta))):
            pair = [w.stow["a"], w.stow["b"]]
            pair[i] = q
            w.set(pair[0], pair[1], base, gaps, article)
            self.checks += 1
            room, own, grasp, _ = w.clearance(held=z["tag"], graze=self.thin)
            out = min(out, room, own, grasp + self.spare, w.housing())
            if out < 0.:
                break
        return float(out)


class Ride:
    """RRT-Connect over lift, shoulder, elbow, yaw and base with a fixed pitch and roll."""

    def __init__(self, skill, ctx, tag, other, wrist, need, low, high):
        self.p, self.ctx, self.i, self.other, self.wrist, self.need = skill.p, ctx, "ab".index(tag), other, wrist, need
        self.low, self.high, self.rng = low, high, skill.p.rng

    def free(self, s):
        if np.any(s < self.low - 1e-9) or np.any(s > self.high + 1e-9):
            return False
        pair = [None, None]
        pair[self.i], pair[1 - self.i] = np.r_[s[:4], self.wrist], self.other
        c, _, fixed = self.p.clearance(self.ctx.moved(base=float(s[4])), np.stack(pair))
        return fixed and c >= self.need

    def edge(self, a, b):
        n = max(1, int(np.ceil(np.max(np.abs(b - a) * WEIGHT) / FINE)))
        return all(self.free(a + (b - a) * (i / n)) for i in sorted(range(1, n + 1), key=lambda i: (i != n, -((i * 0x9E3779B1) & 0xFFFF))))

    def path(self, a, b, budget=BUDGET):
        if not (self.free(a) and self.free(b)):
            return None
        if self.edge(a, b):
            return [a, b]
        top = self.high[0] - .002
        for z in (*np.arange(max(a[0], b[0]), top, .04), top):         # up, across, down
            for order in (((1, 2, 3, 4),), ((4,), (1, 2, 3)), ((1, 2, 3), (4,))):
                way = [a, np.r_[z, a[1:]]]
                for group in order:
                    s = way[-1].copy()
                    s[list(group)] = b[list(group)]
                    way.append(s)
                way.append(b)
                if all(self.edge(u, v) for u, v in zip(way, way[1:])):
                    return self.shorter(way)
        trees, first = ([(a, None)], [(b, None)]), self.p.calls

        def extend(tree, target, on):
            j = int(np.argmin([np.max(np.abs(n[0] - target) * WEIGHT) for n in tree]))
            while True:
                d = target - tree[j][0]
                far = np.max(np.abs(d) * WEIGHT)
                if far < 1e-9:
                    return j, True
                new = target if far <= STEP else tree[j][0] + d * (STEP / far)
                if not self.edge(tree[j][0], new):
                    return j, False
                tree.append((new, j))
                j = len(tree) - 1
                if far <= STEP:
                    return j, True
                if not on:
                    return j, False

        def trace(tree, n):
            out = []
            while n is not None:
                out.append(tree[n][0])
                n = tree[n][1]
            return out
        k = 0
        while self.p.calls - first < budget:
            one, two = trees[k % 2], trees[1 - k % 2]
            j, _ = extend(one, self.rng.uniform(self.low, self.high), False)
            m, met = extend(two, one[j][0], True)
            if met:
                way = trace(one, j)[::-1] + trace(two, m)[1:]
                return self.shorter(way if k % 2 == 0 else way[::-1])
            k += 1
        return None

    def shorter(self, way, tries=40):
        way = list(way)
        for _ in range(tries):
            if len(way) <= 2:
                break
            i, j = sorted(self.rng.choice(len(way), 2, replace=False))
            if j - i > 1 and self.edge(way[i], way[j]):
                way[i + 1:j] = []
        return way


def reach(skill, tag, other, branch, base, pre, ctx, gaps):
    """The way of the empty hand from its parked pose to ``pre``, as in fable.skills.PickPlace.candidate. -> dict(path, far, back, clearance) or None"""
    p, w, i = skill.p, skill.w, "ab".index(tag)
    where, free = (base, 0., 0.), Context(base=base, gaps=gaps)

    def both(q):
        pair = [None, None]
        pair[i], pair[1 - i] = q, other
        return np.stack(pair)

    def joints(pose):
        q, _ = kin.inverse(w.arms[tag], pose, where, branch)
        q[3] = kin.wrap(q[3])
        return both(q)
    start, targets = both(w.stow[tag]), [(None, joints(pre))]
    for cand in skill.standoffs(w.arms[tag], pre, where, branch):
        if len(targets) > 3:
            break
        if p.line(ctx, tag, cand, pre, branch, other, need=skill.near)[0] and p.ok(free, joints(cand), FLOOR):
            targets.append((cand, joints(cand)))
    path = far = None
    back = 0.
    for need in (p.need, FLOOR):
        for far, q in targets:
            path = path or p.connect(free, start, q, tags=tag, budget=0, need=need)
            if path:
                break
        if path:
            break
    if not path:
        for back in skills.BACK:
            short = Context(base=base - back, gaps=gaps)
            if not p.ok(short, start, FLOOR):
                continue
            for far, q in targets[:3]:
                if p.ok(short, q, FLOOR) and p.slide(free, q, base - back, base, FLOOR)[0]:
                    path = p.connect(short, start, q, tags=tag, budget=skill.budget // 4, need=FLOOR)
                    if path:
                        break
            if path:
                break
    if not path:
        back = 0.
        for far, q in targets[:2]:
            path = p.connect(free, start, q, tags=tag, budget=skill.budget, need=FLOOR)
            if path:
                break
    if not path:
        return None
    moving = free.moved(base=base - back)
    c = min(p.edge(moving, a, b, FLOOR, report=True)[1] for a, b in zip(path, path[1:]))
    return dict(path=path, far=far, back=back, clearance=min(c, p.slide(free, path[-1], base - back, base, FLOOR)[1]) if back else c)


def action(skill, z, g, origin, goal, theta, stops):
    """One whole action, or None. The reasons are counted where the skill counts them."""
    w, p, d, tag = skill.w, skill.p, skill.room, z["tag"]
    arm, i, idle = w.arms[tag], "ab".index(tag), "b" if tag == "a" else "a"
    w.rest[tag], w.rest[idle] = w.stow[tag], skill.parked(idle)
    other, grip, put = w.rest[idle], g.tcp, skills.moved_grasp(g.tcp, origin, goal, theta)
    one, two = d["drive"] + z["shift"], d["drive"] + z["shift2"]
    pres, aways = skill.offsets(arm, grip, (one, 0., 0.), z["branch"]), skill.offsets(arm, put, (two, 0., 0.), z["branch2"], least=.066)
    if not pres or not aways:
        return skill.reject("reach")[0]
    if not skill.fits(tag, g, g.gap):
        return skill.reject("fit")[0]
    order = (lambda x: (x, .092)) if tag == "a" else (lambda x: (.092, x))
    thin = SUPPORTS if d["dims"][2] < .045 else ()
    ctx = Context(base=one, gaps=order(g.gap), held=tag, graze=thin)
    placed = Context(base=two, gaps=order(g.gap), held=tag, graze=thin, article=tuple(skills.article_pose_at(w, goal, theta)))

    def first(ways, ctx, branch, out=False):
        why = None
        for cand in ways:
            ok, _, why, q = p.line(ctx, tag, *((grip if not out else put, cand) if out else (cand, grip)), branch, other, need=skill.near)
            if ok:
                return cand, q, None
        return None, None, why
    pre, q_grip, why = first(pres, ctx, z["branch"])
    if pre is None:
        return skill.reject("enter", why)[0]
    away, _, why = first(aways, placed, z["branch2"], out=True)
    if away is None:
        return skill.reject("withdraw", why)[0]
    carry = Context(base=one, gaps=order(g.width), held=tag, closed=True, graze=thin, attach=(relative(w, tag, q_grip, one),), touching=SUPPORTS)
    up = down = why = None
    for h in UPS:
        ok, _, why, q_up = p.line(carry, tag, grip, skills.shifted(grip, (0., 0., h)), z["branch"], other, need=skill.near)
        if ok:
            up = h
            break
    for h in DOWNS if up else ():
        above = skills.shifted(put, (0., 0., h))
        ok, _, why, _ = p.line(carry.moved(base=two), tag, above, put, z["branch2"], other, need=skill.near)
        if ok:
            down, q_down = h, kin.inverse(arm, above, (two, 0., 0.), z["branch2"])[0]
            break
    if down is None:
        return skill.reject("carry", why)[0]
    q_down[3] = q_up[3] + kin.wrap(q_down[3] - q_up[3])
    if not arm.lower[3] <= q_down[3] <= arm.upper[3]:
        q_down[3] = kin.wrap(q_down[3])
    free = carry.moved(touching=())
    ride = Ride(skill, free, tag, other, q_up[4:], skill.carry, np.r_[arm.lower[:4], d["drive"] + stops[0]], np.r_[arm.upper[:4], d["drive"] + stops[1]])
    way = ride.path(np.r_[q_up[:4], one], np.r_[q_down[:4], two])
    if way is None:
        return skill.reject("carry", ("ride", "none"))[0]
    got = reach(skill, tag, other, z["branch"], one, pre, ctx, order(g.gap))
    if got is None:
        return skill.reject("transit")[0]
    return program(skill, z, g, dict(got, pre=pre, grip=grip, up=up, put=put, away=away, way=way, wrist=q_up[4:], goal=goal))


def program(skill, z, g, x):
    d, w, tag, i = skill.room, skill.w, z["tag"], "ab".index(z["tag"])
    room = domain.shift(d, z["shift"])
    prog = Program(dict(skill.c, room=room), w.arms, np.tile(w.b.d.velocity, (2, 1)), np.stack([w.stow["a"], w.stow["b"]]), primary=tag)
    prog.gap, prog.width, prog.screen = g.gap, g.width, x["clearance"]
    prog.effort = skill.squeeze or (skills.squeeze(d, g.force) if d["item"] in skills.ROUND else g.force)
    prog.notes = dict(arm=tag, branch=z["branch"], shift_mm=1e3 * z["shift"], grasp=g.label, lift_mm=1e3 * x["up"], clearance_mm=1e3 * x["clearance"], drive_in_mm=1e3 * x["back"],
                      place_shift_mm=1e3 * float(np.linalg.norm(x["goal"][:2] - skills.goal_pose(d)[0][:2])), turn_deg=float(np.degrees(z["turn"])),
                      ride_mm=round(1e3 * (z["shift2"] - z["shift"]), 1), elbow="other" if z["branch2"] != z["branch"] else "same", rides=len(x["way"]) - 1)
    prog.add("Stand by", .4)
    prog.add("Approach", 1.98, base=room["drive"] - x["back"])
    if not x["back"]:
        prog.add("Park", .60)
    for q in x["path"][1:]:
        prog.add("Reach", 1.2, joints={tag: q[i]})
    if x["back"]:
        prog.add("Advance", 1.2, base=room["drive"])
        prog.add("Park", .60)
    if x["far"] is not None:
        prog.add("Reach", 1.3, cart={tag: (x["pre"], z["branch"])})
    prog.add("Enter", 1.5, cart={tag: (x["grip"], z["branch"])})
    prog.add("Grip", prog.shut("Grip", 1.70 + g.longer, g.width), grip=tag)
    prog.add("Lift", 1.55, cart={tag: (skills.shifted(x["grip"], (0., 0., x["up"])), z["branch"])}, grip=tag)
    for a, b in zip(x["way"], x["way"][1:]):
        hand = np.array([kin.forward(w.arms[tag], np.r_[s[:4], x["wrist"]], (s[4], 0., 0.))[:3] for s in a + np.linspace(0, 1, 21)[:, None] * (b - a)])
        prog.add("Transfer", max(.8, 1.875 * float(np.linalg.norm(np.diff(hand, axis=0), axis=1).sum()) / SPEED), joints={tag: np.r_[b[:4], x["wrist"]]}, base=float(b[4]), grip=tag)
    prog.add("Place", 1.55, cart={tag: (x["put"], z["branch2"])}, grip=tag)
    prog.add("Release", 1.25)
    prog.add("Withdraw", 1.68, cart={tag: (x["away"], z["branch2"])})
    prog.add("Settle", .47)
    return prog.finish()


def plan(case, room, prepare=None, left=np.inf, **options):
    """-> (program or None, note). As control.wide.plan."""
    if room["item"] not in skills.SINGLE:
        return None, dict(tried=0, why="one arm and a free article only")
    skill = skills.make(case, room, **options)
    how = prepare(skill) if prepare else None
    kept = wide.DRAWS, wide.REFINED
    s, prog, tried, more = Search(skill, case["seed"], stem=True), None, 0, {}
    try:
        wide.DRAWS, wide.REFINED = DRAWS, REFINED
        pool = s.best()
    finally:
        wide.DRAWS, wide.REFINED = kept
    wide.ways(skill, np.random.default_rng([case["seed"], 9000]))
    good = [x for x in pool if x[0] >= skill.near]
    good = [good[j] for j in s.rng.permutation(len(good))]
    good.sort(key=lambda x: x[0] < .006)        # roomy ones first, and among them in any order: neighbours in the pool fail alike
    each, poses = COMPILED if how == "c" else CHECK, s.checks

    def late():
        return skill.p.calls > CHECKS or SETUP + each * (s.checks + skill.p.calls) > left

    def whole(z):
        nonlocal tried
        tcp, width = s.grasp(z)
        g = skills.Grasp(f"ride{tried}", tcp, width, 5. if room["item"] in ("spoon", "block") else 9., f"ride{tried}")
        tried += 1
        found = action(skill, z, g, s.origin, s.goal + [z["gx"], z["gy"], 0.], s.theta + z["turn"], s.stops)
        return found if found is not None and found.check["feasible"] else None
    for _, z in good[:TRIED]:
        if late():
            break
        prog = whole(z)
        if prog is not None:
            break
    if prog is not None:
        first = hypot(z["gx"], z["gy"])
        nearer = wide.closer(s, whole, z, pool, late, prog.screen - wide.LESS)
        prog, more = nearer or prog, dict(first_mm=round(1e3 * first, 1), nearer=nearer is not None)
    checks = s.checks + skill.p.calls
    return prog, dict(tried=tried, checks=checks, poses=poses, best_mm=round(1e3 * pool[0][0], 1), found=prog is not None, think_s=search_s(checks, how, room["item"]),
                      stages=dict(skill.log), witness={k: dict(v.most_common(3)) for k, v in skill.witness.items() if v}, **more)
