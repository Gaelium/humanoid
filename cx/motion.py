"""Single-arm planning with batched IK and bounded memoization.

Adapted from fable/plan.py (Planner.line) and fable/skills.py
(PickPlace.offsets and standoffs), 9824e719022a6a34198d291a9e92998af14a4aaa.
The frozen implementation remains the independently runnable control.
This module operates only on one static rigid scene per skill instance.
It never caches simulated contacts, observations or feedback.
"""
from collections import Counter
import numpy as np

from .reference import FABLE


def insert(cache, key, value, capacity):
    # Bounded memory per request even when a sparse search never hits.
    # Clearing affects cost only. A miss always repeats the full calculation.
    if len(cache) >= capacity:
        cache.clear()
    cache[key] = value
    return value


def packed(a):
    """Exact double bytes in fixed shape. No quantization of near-contact inputs."""
    return np.asarray(a, dtype=np.float64).tobytes()


def stations(kin, arm, start, end, base0, base1, branch, step):
    """Same sample count, orientation interpolation and base travel as Planner.line."""
    u = np.asarray(start, dtype=float)
    delta = np.asarray(end, dtype=float) - u
    delta[3] = kin.wrap(delta[3])
    travel = max(np.linalg.norm(delta[:3]), .16*np.abs(delta[3:]).max(), abs(base1-base0))
    n = max(2, int(np.ceil(travel / step)))
    along = np.linspace(0., 1., n+1)
    bases = base0 + along*(base1-base0)
    poses = u + along[:, None]*delta
    q, margin = kin.inverse(arm, poses, (bases, 0., 0.), branch)
    return bases, q, float(margin.min())


def moves(kin, pose, least):
    """Stack all the original straight approach directions in the original order."""
    R = kin.hand_axes(pose)
    u, width = R[:, 0], R[:, 2]
    rows = [-distance*u for distance in (.095, .080, .068, .065, .045)]
    if abs(u[2]) > .35:
        for sign in (1., -1.):
            plane = sign*np.array([width[0], width[1], 0.])
            norm = np.linalg.norm(plane)
            if plane[0] < -.2 and norm > .5:
                plane /= norm
                rows.extend(d*plane for d in (.10, .16, .22, .075))
                rows.append(.075*plane + (0., 0., .012))
        rows.extend(((-.085, 0., 0.), (-.16, 0., 0.), (-.22, 0., 0.), (-.085, 0., .012)))
    return [row for row in rows if np.linalg.norm(row) >= least]


def reachable(kin, arm, pose, base, branch, deltas):
    if not len(deltas):
        return []
    candidates = np.tile(np.asarray(pose, dtype=float), (len(deltas), 1))
    candidates[:, :3] += deltas
    _, margin = kin.inverse(arm, candidates, base, branch)
    return list(candidates[margin >= 0.])


class StaticChecks:
    """Wrap a single frozen planner, leaving its search, model and PRNG in place.

    Installation is limited to PickPlace with independent lifts. Every
    relevant result is an explicit return value there. On a hit the
    scratch MuJoCo data need not represent the last queried state. Never
    use this cache with consumers of that scratch state, online feedback,
    mutable maps, tied lifts, or other task families.
    """
    def __init__(self, skill, kin, plan):
        if skill.w.tied:
            raise ValueError("The parked-arm transform is dynamic for tied lifts")
        self.p, self.kin, self.plan = skill.p, kin, plan
        self.direct = self.p.clearance
        self.points, self.segments, self.approaches = {}, {}, {}
        self.stats = Counter()
        self.p.clearance = self.clearance
        self.p.line = self.line
        skill.offsets = self.offsets
        skill.standoffs = self.standoffs

    def offsets(self, arm, pose, where, branch, least=0.):
        key = (arm.tag, packed(pose), tuple(where), branch, least)
        if key not in self.approaches:
            points = reachable(self.kin, arm, pose, where, branch, moves(self.kin, pose, least))
            insert(self.approaches, key, points, 2048)
        else:
            self.stats["offset_hits"] += 1
        return self.approaches[key]

    def standoffs(self, arm, pose, where, branch):
        options = [(0., 0., dz) for dz in (.008, .016, .030)]
        options.extend((-dx, 0., dz) for dx in (.10, .18, .26, .34) for dz in (0., .03, -.03))
        return reachable(self.kin, arm, pose, where, branch, options)

    def clearance(self, ctx, q, with_housing=True):
        # Context includes article transform, contact permissions, both
        # apertures, actual base position, and open/closed status.
        key = (ctx, packed(q), with_housing)
        if key in self.points:
            self.p.calls += 1
            self.stats["point_hits"] += 1
            return self.points[key]
        self.stats["point_misses"] += 1
        return insert(self.points, key, self.direct(ctx, q, with_housing), 8192)

    def line(self, ctx, tag, pose0, pose1, branch, q_other, need=None, step=.006, base1=None):
        target = self.p.need if need is None else need
        end = ctx.base if base1 is None else base1
        key = (ctx, tag, packed(pose0), packed(pose1), branch, packed(q_other), target, step, end)
        if key in self.segments:
            result, skipped = self.segments[key]
            # Charge the logical budget exactly as if all samples ran.
            self.p.calls += skipped
            self.stats["line_hits"] += 1
            self.stats["checks_reused_in_lines"] += skipped
            return result
        before = self.p.calls
        self.stats["line_misses"] += 1
        result = self.compute(ctx, tag, pose0, pose1, branch, q_other, target, step, end)
        insert(self.segments, key, (result, self.p.calls-before), 8192)
        return result

    def compute(self, ctx, tag, pose0, pose1, branch, other, target, step, end):
        bases, q, margin = stations(self.kin, self.p.w.arms[tag], pose0, pose1,
                                     ctx.base, end, branch, step)
        if margin < 0.:
            return False, margin, ("reach", self.plan.AXES_NOTE), None
        q[:, 3] = q[0, 3] + np.unwrap(q[:, 3] - q[0, 3])
        if np.abs(np.diff(q, axis=0)*self.plan.WEIGHT).max() > 4.*step + .02:
            return False, -1., ("branch", "jump"), None
        pair = np.empty((2, 6))
        idx = "ab".index(tag)
        pair[1-idx] = other
        worst = self.p.w.margin
        for x, position in zip(bases, q, strict=True):
            pair[idx] = position
            state = ctx if x == ctx.base else ctx.moved(base=float(x))
            value, witness, valid = self.clearance(state, pair)
            if not valid or value < target:
                return False, float(value if valid else -1.), witness, None
            worst = min(worst, value)
        return True, float(worst), None, q[-1].copy()


def accelerate(skill):
    """Install the tested implementation only on a fresh pinned PickPlace."""
    from fable import kin, plan, skills
    if (type(skill) is not skills.PickPlace or type(skill.p) is not plan.Planner
            or skill.p.calls or hasattr(skill, "static_checks")):
        raise ValueError(f"Expected a fresh single-arm planner from {FABLE}")
    skill.static_checks = StaticChecks(skill, kin, plan)
    return skill
