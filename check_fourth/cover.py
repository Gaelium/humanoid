"""Fourth check: how often does the interval that respects tasks (score.compare.over_tasks) hold the truth on data that I draw?

    python -m check_fourth.cover [TRIALS]

Own worlds, own truth. A trial draws 15 tasks from an endless population of tasks and some requests of each. The truth is the mean over that
population. Both ends are counted apart. "inside" is what the tool also gets: Wilson's or Tango's interval of independent requests.
"""
import sys

import numpy as np
from scipy.stats import beta

from fable.compare import wilson
from score import compare


def rates(kind, n, rng):
    """Chance of success of n tasks, and its mean over the population."""
    if kind == "beta .5 wide":                      # some tasks nearly always work, some nearly never
        return rng.beta(.6, .6, n), .5
    if kind == "beta .7":
        return rng.beta(1.4, .6, n), .7
    if kind == "beta .48 narrow":
        return rng.beta(9.6, 10.4, n), .48
    if kind == "all alike .5":
        return np.full(n, .5), .5
    if kind == "two kinds .75":                     # a quarter of the tasks never works
        return np.where(rng.random(n) < .25, 0., 1.), .75
    if kind == "beta .9":
        return rng.beta(2.7, .3, n), .9
    if kind == "one bad in ten .9":
        return np.where(rng.random(n) < .1, 0., 1.), .9
    if kind == "like base02 firstbuild":            # counts per task of known firstbuild, shrunk a little, as the population
        p = LIKE
        return p[rng.integers(len(p), size=n)], float(p.mean())
    raise KeyError(kind)


def base():
    from simq import store
    got = {}
    for x in store.results("base02"):
        for r in x["record"]["runs"]:
            if r["controller"] == "known" and r["condition"]["name"] == "firstbuild":
                got.setdefault(r["request"]["task"], []).append(r["delivered_with_touch"])
    return np.array([(sum(v) + .5) / (len(v) + 1) for v in got.values()])


LIKE = base()


def steps(kind, n, rng):
    """(chance to gain, chance to lose) per task, and the mean difference of the population."""
    if kind == "nothing changes much":
        return np.full(n, .08), np.full(n, .08), 0.
    if kind == "helps all alike +15":
        return np.full(n, .20), np.full(n, .05), .15
    if kind == "helps a third by 60":
        hit = rng.random(n) < 1 / 3
        return np.where(hit, .6, 0.), np.zeros(n), .2
    if kind == "helps some, harms some":
        u = rng.random(n)
        return np.where(u < .3, .5, .03), np.where(u > .8, .5, .03), .3 * .5 + .7 * .03 - .2 * .5 - .8 * .03
    if kind == "smooth, sd 20":
        d = np.clip(rng.normal(.1, .2, n), -.9, .9)
        return np.clip(d, 0, None) + .05, np.clip(-d, 0, None) + .05, None
    if kind == "one task in ten by 80":
        return np.where(rng.random(n) < .1, .8, 0.), np.zeros(n), .08
    raise KeyError(kind)


def main(trials):
    rng = np.random.default_rng(777)
    print(f"{trials} trials each, 15 tasks. Share of trials whose 95% interval holds the truth; (truth below the interval / above it); mean width in points")
    print("rates                        requests per task   by task                      independent requests")
    for kind in ("beta .5 wide", "beta .7", "beta .48 narrow", "all alike .5", "two kinds .75", "like base02 firstbuild", "beta .9", "one bad in ten .9"):
        for k in (4, 10):
            hits, low, high, plain, width, narrow = 0, 0, 0, 0, 0., 0.
            for _ in range(trials):
                p, truth = rates(kind, 15, rng)
                won = rng.binomial(k, p)
                inside = wilson(int(won.sum()), 15 * k)
                a, b = compare.over_tasks(won, [k] * 15, inside, 0.)
                hits += a <= truth <= b
                low += truth < a
                high += truth > b
                plain += inside[0] <= truth <= inside[1]
                width, narrow = width + b - a, narrow + inside[1] - inside[0]
            print(f"  {kind:26s}{k:4d}      {100 * hits / trials:5.1f}% ({low} / {high}), {100 * width / trials:4.0f} wide   {100 * plain / trials:5.1f}%, {100 * narrow / trials:4.0f} wide", flush=True)
    print("differences")
    for kind in ("nothing changes much", "helps all alike +15", "helps a third by 60", "helps some, harms some", "smooth, sd 20", "one task in ten by 80"):
        if kind == "smooth, sd 20":
            g, l, _ = steps(kind, 2000000, rng)
            smooth = float((g - l).mean())
        for k in (4, 10):
            hits, low, high, plain, width, narrow, false = 0, 0, 0, 0, 0., 0., 0
            for _ in range(trials):
                g, l, truth = steps(kind, 15, rng)
                truth = smooth if truth is None else truth
                u = rng.random((15, k))
                up, down = (u < g[:, None]).sum(axis=1), ((u >= g[:, None]) & (u < (g + l)[:, None])).sum(axis=1)
                inside = [float(x) for x in compare.interval(15 * k, int(up.sum()), int(down.sum()))]
                a, b = compare.over_tasks(up - down, [k] * 15, inside)
                hits += a <= truth <= b
                low += truth < a
                high += truth > b
                plain += inside[0] <= truth <= inside[1]
                false += compare.signs([int(x) for x in up - down]) < .05
                width, narrow = width + b - a, narrow + inside[1] - inside[0]
            print(f"  {kind:26s}{k:4d}      {100 * hits / trials:5.1f}% ({low} / {high}), {100 * width / trials:4.0f} wide   {100 * plain / trials:5.1f}%, {100 * narrow / trials:4.0f} wide; p by task under 0.05 in {100 * false / trials:.1f}%, truth {100 * truth:+.1f}", flush=True)
    # an exact bound for comparison: 15 tasks, all or nothing, so the tasks are the only data
    print("all or nothing, exact by Clopper and Pearson against the tool: tasks that work of 15, tool, exact")
    for w in (15, 14, 13, 11, 8):
        a, b = compare.over_tasks([10 * (i < w) for i in range(15)], [10] * 15, wilson(10 * w, 150), 0.)
        c, d = beta.ppf(.025, w, 16 - w), 1. if w == 15 else beta.ppf(.975, w + 1, 15 - w)
        print(f"  {w:3d}   {100 * a:.0f} to {100 * b:.0f}   {100 * c:.0f} to {100 * d:.0f}")


if __name__ == "__main__":
    # the committed 100,000 draws cost 15 ms a call. 4,000 draws move an end by about 0.02 standard errors of the draws and widen nothing
    compare.DRAWS = int(sys.argv[2]) if len(sys.argv) > 2 else 4000
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 2000)
