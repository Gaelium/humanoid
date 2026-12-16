"""Batched reach-only rejection on the V single-arm planner.

Adapter for fable/skills.py PickPlace (9824e719022a6a34198d291a9e92998af14a4aaa).
The original method still handles every candidate without a decisive negative
endpoint margin. No inferred joint values enter a command or a clearance test.
"""
from collections import Counter
import math
from time import perf_counter

import numpy as np

from .ik_panel import GROUPS, geometry
from .motion import accelerate

LIMIT = 128
EPS = 1.e-7


def pairs(items, origin, goal, theta, base, moved_grasp):
    if not 0 < len(items) <= LIMIT:
        raise ValueError("Unexpected number of grasps")
    stations = np.empty((2*len(items), 7))
    stations[:, 6] = base
    for i, g in enumerate(items):
        stations[2*i, :6] = g.tcp
        stations[2*i+1, :6] = moved_grasp(g.tcp, origin, goal, theta)
    if not np.isfinite(stations).all():
        raise ValueError("Nonfinite endpoint")
    return stations


def vector(kin, arms, stations):
    # Match PickPlace.candidate's endpoint test in four vector calls.
    where = (stations[:, 6], 0., 0.)
    return np.stack([kin.inverse(arms[tag], stations[:, :6], where, branch)[1]
                     .reshape((-1, 2)).min(axis=1) for tag, branch in GROUPS])


def checked(source, reference):
    if (source.shape != reference.shape or not np.isfinite(reference).all()
            or not np.isfinite(source).all()):
        raise ValueError("Invalid shadow result")
    return dict(max_error=float(np.max(abs(source-reference))),
                skip_changed=int(np.count_nonzero((source < -EPS) != (reference < -EPS))),
                changed=int(np.count_nonzero((source < 0.) != (reference < 0.))),
                unsafe_skip=int(np.count_nonzero((source < -EPS) & (reference >= 0.))))


class Gate:
    """Screen the next slice of a fixed offer list when the first grasp failed."""
    def __init__(self, skill, kin, skills, engine):
        self.skill, self.kin, self.skills = skill, kin, skills
        self.engine = engine
        self.direct, self.propose = skill.candidate, skill.grasps
        self.spec = geometry(skill.w.arms)
        self.stats = Counter()
        self.pending = []
        self.total = 0.
        self.active = None
        skill.grasps = self.grasps
        skill.candidate = self.candidate

    def grasps(self, origin, goal, theta):
        if self.active is not None:
            raise RuntimeError("Nested grasp generator")
        offers = self.propose(origin, goal, theta)
        if type(offers) is not list:
            raise TypeError("Use the original ordered offer list")
        self.current = None
        try:
            for i, grasp in enumerate(offers):
                self.active = (offers, i, origin, goal, theta)
                yield grasp
        finally:
            self.active = None

    def screen(self, offers, i, origin, goal, theta, shift):
        start = perf_counter()
        subset = offers[i:i+LIMIT]
        stations = pairs(subset, origin, goal, theta, self.skill.room["drive"]+shift,
                         self.skills.moved_grasp)
        if self.engine is None:
            res = vector(self.kin, self.skill.w.arms, stations)
            overhead = kernel = 0.
        else:
            res, overhead, kernel = self.engine(self.spec, stations)
            # Keep immutable packets for a post-search audit outside the timer.
            self.pending.append((stations, res))
        if (res.shape != (4, len(subset)) or res.dtype != np.float64 or not np.isfinite(res).all()
                or not math.isfinite(overhead+kernel) or min(overhead, kernel) < 0.):
            raise ValueError("Invalid reach batch")
        self.stats.update(batches=1, predictions=res.size, service_cpu_s=overhead, kernel_ms=kernel)
        self.current = i, shift, res
        self.total += perf_counter()-start

    def candidate(self, tag, branch, shift, g, origin, goal, theta):
        offers, i, o, t, angle = self.active
        if o is not origin or t is not goal or angle != theta or offers[i] is not g:
            raise ValueError("Changed grasp context")
        self.stats["requested"] += 1
        # Preserve the common immediate solution with no speculative packets.
        if self.skill.tried > 4:
            if self.current is None or self.current[0]+self.current[2].shape[1] <= i:
                self.screen(offers, i, origin, goal, theta, shift)
            first, previous, scores = self.current
            if shift != previous or first > i:
                raise ValueError("Inconsistent stop or ordering")
            value = scores[GROUPS.index((tag, branch)), i-first]
            self.stats["screened"] += 1
            if value < -EPS:
                idle = "b" if tag == "a" else "a"
                world = self.skill.w
                world.rest[tag], world.rest[idle] = world.stow[tag], self.skill.parked(idle)
                self.stats["skipped"] += 1
                return self.skill.reject("reach")
            if value <= EPS:
                self.stats["ambiguous"] += 1
        return self.direct(tag, branch, shift, g, origin, goal, theta)

    def audit(self):
        results = [checked(values, vector(self.kin, self.skill.w.arms, stations))
                   for stations, values in self.pending]
        return dict(packets=len(results), max_error=max((r["max_error"] for r in results), default=0.),
                    changed=sum(r["changed"] for r in results), skip_changed=sum(r["skip_changed"] for r in results),
                    unsafe_skip=sum(r["unsafe_skip"] for r in results))


def install(skill, engine):
    from fable import kin, skills
    accelerate(skill)
    return Gate(skill, kin, skills, engine)
