"""Search wider for a plan of one arm after the usual lists of grasps, stops and routes have given none.

Random hand poses at the grip and at the goal, any stop, heading, pitch, height and end place inside the tolerance; the best of every kind are
refined and then go through the skill's own check of a whole action, with more ways in, out and across than its lists have. The safety
gaps are the usual ones. A request that gets a plan in the usual way never comes here.

The number of poses is fixed, so that the answer does not depend on the speed of the computer. Every pose costs two collision checks, and
the robot stands still for all of them (control.core.Think). The search is that of check_judge/refuse.py on int-check2, which found programs
for 7 of the 15 requests of the development set that the exact room refuses, here with a fixed count in place of a fixed time.

The end place of the first program found may lie up to MOVE off the goal, and the scorer allows 25 mm. With ``near`` (off by default) the search goes on from there: the same
pose and the best others are asked again with the end place at the goal, then at most 5, 10 and 15 mm away, and the first program found that keeps as much room as the far one
is taken. The far one stays when nothing nearer plans, or only with less room: known rack 148 lost both first builds to a pad on the basket when 20 mm at the goal were bought with
1.7 mm of the smallest gap (p3h-fit01), and block 140 rubbed along a canister.

For a spoon this search never finds anything. With ``stem`` (off by default) two reasons are taken away: the hand keeps the distance of the usual grasps from the handle (STEM), and a pose is worth
looking at when hand and article keep the 2.0 mm that the planner itself asks for, not 2.5. What is found goes through the skill's own check with its usual gaps, as everything here. Both from the
branch int-study8 (7e5c57c).
"""
from math import atan2, cos, hypot, pi, sin

import numpy as np

from fable import kin, skills

from .core import CHECK, COMPILED, SETUP, search_s

DRAWS, REFINED, TRIED = 24000, 36000, 600      # random poses, refined ones, and how many go through the whole check
CHECKS = 400000                                 # and at most so many collision checks in that, half a minute on this laptop
WAYS = 60, 25                                   # more routes across, more ways in and out
MOVE = .020                                     # m, the farthest end place
RINGS, AGAIN, ASKED = (0., .005, .010, .015), 200, 25   # m from the goal, one after the other; poses looked at for each; how many of them go through the whole check
WORTH = .003                                    # m, less than this nearer is not looked for
STEM = .181                                     # m from the handle of a spoon to the palm, as in the usual grasps. The search draws 150 to 179 mm, which leaves the noses 0.2 mm above the surface
EVEN = .9                                       # share of the cores that such a search really uses, a guess
LESS = .0005                                    # m that a nearer plan may keep less than the first one, of the smallest gap along the way


class Search:
    def __init__(self, skill, seed=0, stem=False):
        self.s, self.w, self.d, self.rng = skill, skill.w, skill.room, np.random.default_rng([seed, 7000])
        d = self.d
        self.origin = np.array([d["x"] + d["drive"], d["y"], d["z"]])
        self.goal, self.theta = skills.goal_pose(d)
        self.stops = min(skill.stops()) - .12, max(skill.stops())
        self.thin = skills.SUPPORTS if d["dims"][2] < .045 else ()
        self.checks = 0
        self.stem = stem and d["item"] == "spoon"
        self.spare = skill.near - skill.p.grasp if self.stem else 0.

    def draw(self):
        r, h = self.rng, self.d["dims"][2]
        q, w = MOVE * np.sqrt(r.uniform()), r.uniform(0, 2 * pi)
        return dict(tag="ab"[r.integers(2)], branch=(1, -1)[r.integers(2)], shift=r.uniform(*self.stops), phi=r.uniform(-pi, pi),
                    pitch=float(r.choice([0., pi / 2, r.uniform(0., pi / 2)])), xc=r.uniform(.150, .179), hk=r.uniform(.25 * h, h),
                    off=float(r.choice([0., r.uniform(-.03, .03)])), turn=float(r.choice([0., r.uniform(-pi, pi)])), face=int(r.integers(4)),
                    gx=q * cos(w), gy=q * sin(w))

    def near(self, z, s):
        r, h = self.rng, self.d["dims"][2]
        g = np.array([z["gx"], z["gy"]]) + s * r.normal(0, .008, 2)
        g *= min(1., MOVE / max(1e-9, np.linalg.norm(g)))
        return dict(z, shift=float(np.clip(z["shift"] + s * r.normal(0, .06), *self.stops)), phi=z["phi"] + s * r.normal(0, .3),
                    pitch=float(np.clip(z["pitch"] + s * r.normal(0, .2), 0., pi / 2)), xc=float(np.clip(z["xc"] + s * r.normal(0, .008), .150, .179)),
                    hk=float(np.clip(z["hk"] + s * r.normal(0, .02), .2 * h, h)), off=float(np.clip(z["off"] + s * r.normal(0, .01), -.035, .035)),
                    turn=z["turn"] + s * r.normal(0, .3), gx=float(g[0]), gy=float(g[1]))

    def grasp(self, z):
        """-> (hand pose at the grip, jaw opening at contact)"""
        d, k = self.d, self.d["item"]
        a, b, _, _ = d["dims"]
        phi, pitch, hk, at, width, xc = z["phi"], z["pitch"], z["hk"], self.origin, a, STEM if self.stem else z["xc"]
        if k == "spoon":
            phi, pitch, hk = d["yaw"] + pi * (z["face"] % 2), max(pitch, .8), .0034
            at, width = at + 2. * z["off"] * np.array([cos(d["yaw"]), sin(d["yaw"]), 0.]), .60 * b
        if k == "block":
            phi, width = d["yaw"] + z["face"] * pi / 2, (b, a)[z["face"] % 2]
        across = np.array([sin(pitch) * cos(phi), sin(pitch) * sin(phi), cos(pitch)])
        pose = skills.inclined(at, hk, xc, pitch, phi)
        pose[:3] += (0. if k == "spoon" else z["off"]) * across
        pose[3] = kin.wrap(pose[3])
        return pose, width

    def value(self, z):
        """The smallest gap, m, that this hand pose keeps at the grip and at the goal. Out of reach: less than -1."""
        w = self.w
        tcp, width = self.grasp(z)
        goal, theta = self.goal + [z["gx"], z["gy"], 0.], self.theta + z["turn"]
        base = self.d["drive"] + z["shift"], 0., 0.
        q, margin = kin.inverse(w.arms[z["tag"]], np.stack([tcp, skills.moved_grasp(tcp, self.origin, goal, theta)]), base, z["branch"])
        if margin.min() < 0.:
            return -1. + max(-1., float(margin.min()))
        i, gap = "ab".index(z["tag"]), min(.104, width + .026)
        gaps, out = (gap, .092) if i == 0 else (.092, gap), self.stands(goal, theta)
        for k, article in enumerate((None, skills.article_pose_at(w, goal, theta))):
            pair = [w.stow["a"], w.stow["b"]]
            pair[i] = q[k]
            w.set(pair[0], pair[1], base, gaps, article)
            self.checks += 1
            room, own, grasp, _ = w.clearance(held=z["tag"], graze=self.thin)
            out = min(out, room, own, grasp + self.spare, w.housing())
        return float(out)

    def stands(self, goal, theta):
        """Gap between the article at the goal and the canisters."""
        d = self.d
        a, b, _, _ = d["dims"]
        yaw, out = d["yaw"] + theta, .012
        for n in d.get("neighbors", ()):
            c = self.origin[:2] + n[:2] - goal[:2]
            if d["item"] in ("block", "spoon"):
                x, y = cos(yaw) * c[0] + sin(yaw) * c[1], -sin(yaw) * c[0] + cos(yaw) * c[1]
                gap = hypot(max(0., abs(x) - .5 * a), max(0., abs(y) - .5 * b)) - .029
            else:
                gap = hypot(*c) - self.s.footprint() - .029
            out = min(out, gap)
        return out

    @staticmethod
    def kind(z):
        """Poses of one kind compete with each other only, so that different ways to do it survive."""
        return z["tag"], z["branch"], round(z["shift"] / .05), round(z["phi"] / .25), round(z["pitch"] / .25), round(z["turn"] / .4)

    def best(self):
        """[(gap, pose)], the best of every kind, best first."""
        pool = {}

        def put(z):
            v = self.value(z)
            if v > pool.get(self.kind(z), (-9.,))[0]:
                pool[self.kind(z)] = v, z
        for _ in range(DRAWS):
            put(self.draw())
        for k in range(REFINED):
            if k % 1000 == 0:
                top = sorted(pool.values(), key=lambda x: -x[0])[:200]
            put(self.near(top[int(len(top) * self.rng.uniform() ** 2)][1], max(.05, 1. - (DRAWS + k) / (DRAWS + REFINED))))
        return sorted(pool.values(), key=lambda x: -x[0])


def ways(skill, rng):
    """Let the skill try more routes after its own: random ones made of straight lines. The checks stay the skill's."""
    carries, offsets = skill.carries, skill.offsets

    def more_carries(grip, put, lip, rise):
        yield from carries(grip, put, lip, rise)
        for _ in range(WAYS[0]):
            up = float(rng.choice([.006, .010, .016, .03, .058, .09, .14])) + (lip if lip and rng.uniform() < .7 else 0.)
            a, e = skills.shifted(grip, (0., 0., up)), skills.shifted(put, (0., 0., float(rng.choice([.006, .010, .016, .03, .058, .09]))))
            way = []
            for s in sorted(rng.uniform(0, 1, rng.integers(1, 4))):
                v = a + s * (e - a)
                v[3] = a[3] + s * kin.wrap(e[3] - a[3]) + rng.normal(0, .3)
                v[:3] += -rng.uniform(0, .4), rng.normal(0, .06), rng.choice([0., rng.uniform(0, .12)])
                way.append(v)
            yield up, [a, *way, e]

    def more_offsets(arm, pose, where, branch, least=0.):
        out = list(offsets(arm, pose, where, branch, least=least))
        u = kin.hand_axes(pose)[:, 0]
        for _ in range(WAYS[1]):
            m = -rng.uniform(.05, .20) * u + rng.uniform(0, .12) * np.array([-1., rng.normal(0, .3), 0.]) + [0., 0., rng.uniform(0, .04)]
            cand = skills.shifted(pose, m)
            if np.linalg.norm(m) >= least and kin.inverse(arm, cand, where, branch)[1] >= 0.:
                out.append(cand)
        return out
    skill.carries, skill.offsets = more_carries, more_offsets


def plan(case, room, prepare=None, near=False, stem=False, left=np.inf, cores=1, **options):
    """-> (program or None, note). ``prepare``: as in control/roomy.py. ``near``: spend a far end place only when nothing nearer plans. ``left``: s that the robot may still think;
    only the search for a nearer place goes by it. ``cores``: how many poses a computer can rate at a time (EVEN); the note says what that spares, and the search stays the same."""
    if room["item"] not in skills.SINGLE:
        return None, dict(tried=0, why="one arm and a free article only")
    skill = skills.make(case, room, **options)
    how = prepare(skill) if prepare else None
    s, prog = Search(skill, case["seed"], stem), None
    pool = s.best()
    poses, tried, more = s.checks, 0, {}
    ways(skill, np.random.default_rng([case["seed"], 9000]))

    def whole(z):
        """The program with this pose, or None."""
        nonlocal tried
        tcp, width = s.grasp(z)
        g = skills.Grasp(f"own{tried}", tcp, width, 5. if room["item"] in ("spoon", "block") else 9., f"own{tried}")
        tried += 1
        c, parts = skill.candidate(z["tag"], z["branch"], z["shift"], g, s.origin, s.goal + [z["gx"], z["gy"], 0.], s.theta + z["turn"])
        found = None if c is None else skill.program((c, dict(parts, turn=z["turn"])))
        return found if found is not None and found.check["feasible"] else None
    for v, z in pool[:TRIED]:
        if v < skill.near or skill.p.calls > CHECKS:
            break
        prog = whole(z)
        if prog is not None:
            break
    if near and prog is not None:
        most, first = (left - SETUP) / (COMPILED if how == "c" else CHECK), hypot(z["gx"], z["gy"])
        nearer = closer(s, whole, z, pool, lambda: s.checks + skill.p.calls > most, prog.screen - LESS)
        prog, more = nearer or prog, dict(first_mm=round(1e3 * first, 1), nearer=nearer is not None)
    checks = s.checks + skill.p.calls
    if cores > 1:                               # draws come by themselves, refined ones in blocks of 1000 that look only at what was there before the block
        more["spared_s"] = round((1. - 1. / (EVEN * cores)) * poses * (COMPILED if how == "c" else CHECK), 2)
    return prog, dict(tried=tried, checks=checks, best_mm=round(1e3 * pool[0][0], 1), found=prog is not None, think_s=search_s(checks, how, room["item"]), **more)


def closer(s, whole, z, pool, late, room=0.):
    """The first program that keeps ``room`` m and whose end place is in a smaller ring around the goal than that of pose ``z``, or None. ``late``: is there no time left?"""
    far = hypot(z["gx"], z["gy"])

    def pulled(x, r):
        k = min(1., r / max(1e-9, hypot(x["gx"], x["gy"])))
        return dict(x, gx=k * x["gx"], gy=k * x["gy"])
    for r in RINGS:
        if r > far - WORTH:
            return None
        rated = []
        for n, x in enumerate([z, *(x for _, x in pool[:AGAIN])]):
            if late():
                return None
            x = pulled(x, r)
            v = s.value(x)
            if v >= max(s.s.near, room - .001):     # cheaper, and it leaves the random routes to the poses that have a chance: known sink 57 got 10 mm nearer with it and nothing without
                rated.append((n > 0, -v, n, x))     # the pose that is known to work first
        for *_, x in sorted(rated, key=lambda x: x[:3])[:ASKED]:
            if late():
                return None
            prog = whole(x)
            if prog is not None and prog.screen >= room:
                return prog
    return None
