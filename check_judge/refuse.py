"""Was a refused request impossible, or was the planner too careful? simq entry: check_judge.refuse:job, parameters index and margins.

1. canister   Could the article stand within 25 mm of its goal at all, beside the canisters that are fixed to the worktop? Plain geometry.
2. poses      Own random search over hand poses, stops, arms, elbows and end headings, far finer than the planner's list: the largest gap (mm,
              negative: overlap) that one hand pose keeps both at the grip and at the goal. "ahead": the base drives straight ahead as in all
              programs. "free": it may also stand up to 25 cm to a side and turn up to 30 degrees, which no program of this planner does.
3. plan       The best of those poses go through the planner's own check of a whole action. margins "own": its safety gaps (2.5, 4, 6, 8 mm);
              "thin": all of them 0.5 mm. The planner's fixed list of grasps and stops is not used.
4. run        If that gives a program, it is run and scored under the four conditions as in base02. Simulated.
"""
from math import atan2, cos, hypot, pi, sin
import time

import numpy as np

THIN = dict(NEAR=.0005, CARRY=.0005, FLOOR=.0005)


def canister(room, task):
    """Least shift (mm) of the goal that lets the article stand clear of every canister, over all allowed headings. More than 25 is impossible."""
    from robot.home_motion import destination
    if not room.get("neighbors"):
        return 0.
    goal = np.array(destination(room)[0][:2]) - [room["x"], room["y"]]
    a, b, h, _ = room["dims"]
    cans = [np.array(n[:2]) for n in room["neighbors"]]
    if task in ("cup", "mug", "bowl", "plate", "shelf", "sink", "rack", "palmbrush"):
        gap = lambda p, c, yaw: hypot(*(p - c)) - .5 * a
        yaws = [0.]
    else:
        def gap(p, c, yaw):
            d = c - p
            x, y = cos(yaw) * d[0] + sin(yaw) * d[1], -sin(yaw) * d[0] + cos(yaw) * d[1]
            return hypot(max(0., abs(x) - .5 * a), max(0., abs(y) - .5 * b))
        yaws = np.linspace(0, pi, 37)
    best = 1.
    for r in np.arange(0., .0601, .001):
        for w in np.linspace(0, 2 * pi, 73):
            p = goal + r * np.array([cos(w), sin(w)])
            if any(all(gap(p, c, y) >= .029 for c in cans) for y in yaws):
                best = min(best, r)
        if best < 1.:
            break
    return round(1000 * best, 1)


class Search:
    def __init__(self, skill, seed, free):
        from fable import skills
        self.s, self.w, self.d, self.rng, self.free = skill, skill.w, skill.room, np.random.default_rng(seed), free
        d = self.d
        self.origin = np.array([d["x"] + d["drive"], d["y"], d["z"]])
        self.goal, self.theta = skills.goal_pose(d)
        self.stops = min(skill.stops()), max(skill.stops())
        self.dish = d["item"] in skills.DISHES
        self.thin = skills.SUPPORTS if d["dims"][2] < .045 else ()

    def draw(self):
        r, d = self.rng, self.d
        a, b, h, _ = d["dims"]
        z = dict(tag="ab"[r.integers(2)], branch=(1, -1)[r.integers(2)], shift=r.uniform(self.stops[0] - .12, self.stops[1]), phi=r.uniform(-pi, pi),
                 pitch=r.choice([0., pi / 2, r.uniform(0., pi / 2)]), xc=r.uniform(.150, .181), hk=r.uniform(.25 * h, h), off=r.choice([0., r.uniform(-.03, .03)]),
                 turn=r.uniform(-.16, .16) if self.dish else r.choice([0., r.uniform(-pi, pi)]), gx=0., gy=0., y=0., yaw=0.)
        z["face"] = int(r.integers(4))
        if self.free:
            z.update(y=r.uniform(-.25, .25), yaw=r.uniform(-.52, .52))
        q, w = .024 * np.sqrt(r.uniform()), r.uniform(0, 2 * pi)
        z.update(gx=q * cos(w), gy=q * sin(w))
        return z

    def near(self, z, s):
        r, d = self.rng, dict(z)
        d["shift"] = float(np.clip(z["shift"] + s * r.normal(0, .06), self.stops[0] - .12, self.stops[1]))
        d["phi"] += s * r.normal(0, .3)
        d["pitch"] = float(np.clip(z["pitch"] + s * r.normal(0, .2), 0., pi / 2))
        d["xc"] = float(np.clip(z["xc"] + s * r.normal(0, .008), .150, .181))
        d["hk"] = float(np.clip(z["hk"] + s * r.normal(0, .02), .2 * self.d["dims"][2], self.d["dims"][2]))
        d["off"] = float(np.clip(z["off"] + s * r.normal(0, .01), -.035, .035))
        d["turn"] = float(np.clip(z["turn"] + s * r.normal(0, .06), -.16, .16)) if self.dish else z["turn"] + s * r.normal(0, .3)
        g = np.array([z["gx"], z["gy"]]) + s * r.normal(0, .008, 2)
        g *= min(1., .024 / max(1e-9, np.linalg.norm(g)))
        d.update(gx=float(g[0]), gy=float(g[1]))
        if self.free:
            d["y"], d["yaw"] = float(np.clip(z["y"] + s * r.normal(0, .05), -.25, .25)), float(np.clip(z["yaw"] + s * r.normal(0, .1), -.52, .52))
        return d

    def grasp(self, z):
        """-> hand pose at the grip, jaw opening at contact"""
        d, k = self.d, self.d["item"]
        a, b, h, _ = d["dims"]
        phi, pitch, hk, at, width = z["phi"], z["pitch"], z["hk"], self.origin, a
        if k == "spoon":
            phi, pitch, hk = d["yaw"] + pi * (z["face"] % 2), max(pitch, .8), .0034
            along = z["off"] * 2
            at, width = at + [along * cos(d["yaw"]), along * sin(d["yaw"]), 0.], .60 * b
        if k == "block":
            phi, width = d["yaw"] + z["face"] * pi / 2, (b, a)[z["face"] % 2]
        u = np.array([cos(pitch) * cos(phi), cos(pitch) * sin(phi), -sin(pitch)])
        v = np.array([sin(pitch) * cos(phi), sin(pitch) * sin(phi), cos(pitch)])
        tcp = at + [0., 0., hk] + (.155 - z["xc"]) * u + (0. if k == "spoon" else z["off"]) * v
        return np.r_[tcp, (phi + pi) % (2 * pi) - pi, pitch, 0.], width

    def value(self, z, tell=False):
        from fable import kin, skills
        w, d = self.w, self.d
        tcp, width = self.grasp(z)
        goal, theta = self.goal + [z["gx"], z["gy"], 0.], self.theta + z["turn"]
        put = skills.moved_grasp(tcp, self.origin, goal, theta)
        base = (d["drive"] + z["shift"], z["y"], z["yaw"])
        q, margin = kin.inverse(w.arms[z["tag"]], np.stack([tcp, put]), base, z["branch"])
        if margin.min() < 0:
            return (-1. + max(-1., float(margin.min())), "reach") if tell else -1. + max(-1., float(margin.min()))
        i, gap = "ab".index(z["tag"]), min(.104, width + .026)
        gaps = (gap, .092) if i == 0 else (.092, gap)
        out, why = 1., None
        for k, art in ((0, None), (1, skills.article_pose_at(w, goal, theta))):
            pair = [w.stow["a"], w.stow["b"]]
            pair[i] = q[k]
            w.set(pair[0], pair[1], base, gaps, art)
            room, own, grasp, who = w.clearance(held=z["tag"], graze=self.thin)
            for x, y in ((room, who), (own, ("self", *(w.own_pair or ()))), (grasp, ("hand on article", *(w.grasp_pair or ()))), (w.housing(), ("housing",))):
                if x < out:
                    out, why = x, (("grip", "goal")[k], *(y or ()))
            if k and not tell and out < -.03:
                break
        # the article itself at the goal against canisters and walls
        if out > -.03 or tell:
            i_, v = w.obj_q, w.v
            gap_ = self.stands(goal, theta)
            if gap_ < out:
                out, why = gap_, ("goal", "article", "canister or wall")
        return (out, why) if tell else out

    def stands(self, goal, theta):
        d = self.d
        a, b, _, _ = d["dims"]
        yaw, out = d["yaw"] + theta, .012
        for n in d.get("neighbors", ()):
            c = self.origin[:2] + n[:2] - goal[:2]
            if d["item"] in ("block", "spoon"):
                x, y = cos(yaw) * c[0] + sin(yaw) * c[1], -sin(yaw) * c[0] + cos(yaw) * c[1]
                gap = hypot(max(0., abs(x) - .5 * a), max(0., abs(y) - .5 * b)) - .029
            else:
                gap = hypot(*c) - .5 * a - .029
            out = min(out, gap)
        return out

    @staticmethod
    def kind(z):
        """Poses of one kind compete with each other only, so that different ways to do it survive."""
        return z["tag"], z["branch"], round(z["shift"] / .05), round(z["phi"] / .25), round(z["pitch"] / .25), round(z["turn"] / .4)

    def best(self, seconds):
        """-> ([(gap, pose)] with the best of every kind, best first, how many poses were measured)"""
        t, pool, n = time.perf_counter(), {}, 0

        def put(z):
            v = self.value(z)
            if v > pool.get(self.kind(z), (-9.,))[0]:
                pool[self.kind(z)] = v, z
        while time.perf_counter() - t < .4 * seconds:
            put(self.draw())
            n += 1
        k = 0
        while (used := time.perf_counter() - t) < seconds:
            if k % 1000 == 0:
                top = sorted(pool.values(), key=lambda x: -x[0])[:200]
            put(self.near(top[int(len(top) * self.rng.uniform() ** 2)][1], max(.05, 1. - used / seconds)))
            n, k = n + 1, k + 1
        return sorted(pool.values(), key=lambda x: -x[0]), n


def wider(skill, rng):
    """More ways in, out and across than the planner's lists: after its own ones, random straight-line routes. The checks stay the planner's."""
    from fable import kin, skills
    carries, offsets = skill.carries, skill.offsets

    def more_carries(grip, put, lip, rise):
        yield from carries(grip, put, lip, rise)
        for _ in range(60):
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
        for _ in range(25):
            m = -rng.uniform(.05, .20) * u + rng.uniform(0, .12) * np.array([-1., rng.normal(0, .3), 0.]) + [0., 0., rng.uniform(0, .04)]
            cand = skills.shifted(pose, m)
            if np.linalg.norm(m) >= least and kin.inverse(arm, cand, where, branch)[1] >= 0.:
                out.append(cand)
        return out
    skill.carries, skill.offsets = more_carries, more_offsets


def single(skill, index, margins, seconds, out):
    from fable import skills
    found = None
    wider(skill, np.random.default_rng(9000 + index))
    for name, free in (("ahead", False), ("free", True)):
        if free and found:
            continue
        s = Search(skill, 7000 + index, free)
        pool, n = s.best(seconds)
        top, why = s.value(pool[0][1], tell=True)
        out[name] = dict(tried=n, best_gap_mm=round(1000 * top, 2), limited_by=why, pose={k: round(v, 3) if isinstance(v, float) else v for k, v in pool[0][1].items()})
        need, tried, log, t = (.0025 if margins == "own" else .0005), 0, {}, time.perf_counter()
        out[name]["kinds_clear"] = sum(v >= need for v, _ in pool)
        if free:                    # no program of this planner can stand there: say only whether the poses exist
            continue
        for v, z in pool:
            if v < need or time.perf_counter() - t > 3 * seconds:
                break
            tcp, width = s.grasp(z)
            g = skills.Grasp(f"own{tried}", tcp, width, 5. if s.d["item"] in ("spoon", "block") else 9., f"own{tried}")
            tried += 1
            c, parts = skill.candidate(z["tag"], z["branch"], z["shift"], g, s.origin, s.goal + [z["gx"], z["gy"], 0.], s.theta + z["turn"])
            if c is None:
                log[parts] = log.get(parts, 0) + 1
                continue
            parts["turn"] = z["turn"]
            prog = skill.program((c, parts))
            if prog.check["feasible"]:
                found = prog
                break
        out["whole_actions"] = dict(tried=tried, rejected=log, witnesses={k: dict(v.most_common(3)) for k, v in skill.witness.items() if v}, found=bool(found))
    return found


def plate(case, room, margins, seconds, out):
    """Two hands: the planner's own search with more stops, spreads, end headings and places."""
    from fable import skills_bimanual as two
    t, log = time.perf_counter(), {}
    for n, (turn, dx, dy) in enumerate([(0., 0., 0.), (-.15, 0., 0.), (.15, 0., 0.), (0., -.018, 0.), (0., .018, 0.), (0., 0., .018), (0., 0., -.018), (-.15, 0., .018), (.15, -.018, 0.)]):
        s = two.make(case, room, near=(1.45, 1.31, 1.2, 1.13), moment=.45, **(dict(need=.0005) if margins == "thin" else {}))
        close = s.stops()[1]
        s.stops = lambda close=close: [round(float(x), 4) for x in np.arange(close, -.241, -.03)]
        s.art1 = s.art1 + [dx, dy, 0., turn]
        if margins == "thin":
            s.p.own, s.p.grasp, s.p.house = .001, .0005, .005
        prog = s.plan()
        for k, v in s.log.items():
            log[k] = log.get(k, 0) + v
        out["whole_actions"] = dict(tried=out.get("whole_actions", {}).get("tried", 0) + s.tried, rejected=log, witnesses={k: dict(v.most_common(3)) for k, v in s.witness.items() if v}, found=prog is not None)
        if prog is not None or time.perf_counter() - t > 2 * seconds:
            return prog


def job(p):
    from fable import skills, skills_bimanual
    from rig.planner import accelerate
    from score import controllers, run as runner, sets
    import bodies
    index, margins, seconds = p["index"], p["margins"], p.get("seconds", 60)
    request = sets.request("dev150", index)
    room = controllers.anonymous(request["room"])
    case = controllers.brief(request, bodies.settings("outboard155", "broad"))
    out = dict(index=index, task=request["task"], cell=request["cell"], margins=margins, goal_shift_mm=canister(room, request["task"]))
    kept = {(m, k): getattr(m, k) for m in (skills, skills_bimanual) for k in THIN}
    try:
        if margins == "thin":
            for (m, k) in kept:
                setattr(m, k, THIN[k])
        if request["task"] in ("plate", "bowl"):
            prog = plate(case, room, margins, seconds, out)
        else:
            skill = skills.make(case, room, **(dict(need=.0005) if margins == "thin" else {}))
            if margins == "thin":
                skill.p.own, skill.p.grasp, skill.p.house = .001, .0005, .005
            out["fast"] = accelerate(skill)
            prog = single(skill, index, margins, seconds, out)
    finally:
        for (m, k), v in kept.items():
            setattr(m, k, v)
    if prog is None:
        return out
    out["program"] = dict(gap_mm=round(1000 * prog.screen, 2), notes={k: v for k, v in prog.notes.items()}, s=prog.duration)
    known = controllers.known
    controllers.known = lambda case, room, **kw: controllers.Plan(prog, believed=room, info=dict(checks=0, candidates=0, search={}, fast="own search"))
    try:
        rows = runner.one(dict(set="dev150", index=index, controller="known", conditions=["none", "tuned", "mid", "firstbuild"]))["runs"]
    finally:
        controllers.known = known
    out["runs"] = {r["condition"]["name"]: dict(delivered_with_touch=r["delivered_with_touch"], strict=r["strict"], events=r["events"], cause=r["cause"], end_mm=r["metrics"].get("end_mm"),
                                                hit=r["metrics"].get("interference")) for r in rows}
    return out
