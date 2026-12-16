"""Independent scalar versus batched kinematics checks in a reviewed G7 world."""
import json

import numpy as np

from .frozen import activate
from .motion import accelerate, stations
from .panel import PLAN


def identical(a, b):
    a, b = map(np.asarray, (a, b))
    if a.dtype != b.dtype or a.shape != b.shape or a.tobytes() != b.tobytes():
        raise ValueError("Unequal sample, margin, order, precision or sign")


def main():
    source = activate()
    from fable import g7, kin
    from robot import home_domain
    case, = [dict(r, mode="M") for r in g7.requests() if r["seed"] == PLAN[0]]
    room = home_domain.conditions(case)
    ref = g7.skill_for(case, room, {})
    new = accelerate(g7.skill_for(case, room, {}))
    rng = np.random.default_rng(6102)
    counts = dict(lines=0, stations=0, offsets=0, standoffs=0, source=source)
    for tag in "ab":
        arm = ref.w.arms[tag]
        for branch in (-1, 1):
            for i in range(32):
                start = rng.uniform([.24, -.46, .72, -np.pi, -.3, -np.pi],
                                    [.82, .46, 1.15, np.pi, 1.65, np.pi])
                end = start + rng.normal(0., [.043, .04, .025, .12, .1, .23])
                if i % 4 == 0:
                    end[3] += 2*np.pi
                base, goal = rng.uniform(-.12, .08, size=2)
                if i % 2:
                    goal = base
                pos = base, 0., 0.
                step = .006
                xs, qs, lowest = stations(kin, arm, start, end, base, goal, branch, step)
                delta = end-start
                delta[3] = kin.wrap(delta[3])
                distance = max(np.linalg.norm(delta[:3]), .16*np.abs(delta[3:]).max(), abs(goal-base))
                grid = np.linspace(0., 1., max(2, int(np.ceil(distance/step)))+1)
                expected = base + grid*(goal-base)
                sample = [kin.inverse(arm, start+t*delta, (x, 0., 0.), branch)
                          for t, x in zip(grid, expected, strict=True)]
                q, m = zip(*sample)
                identical(xs, expected)
                identical(qs, q)
                identical(lowest, min(m))
                counts["lines"] += 1
                counts["stations"] += len(xs)
                for least in (0., .066):
                    args = arm, start, pos, branch, least
                    a, b = ref.offsets(*args), new.offsets(*args)
                    identical(a, b)
                    identical(a, new.offsets(*args))
                    counts["offsets"] += len(a)
                a = ref.standoffs(arm, start, pos, branch)
                identical(a, new.standoffs(arm, start, pos, branch))
                counts["standoffs"] += len(a)
    print(json.dumps(counts, sort_keys=True))


if __name__ == "__main__":
    main()
