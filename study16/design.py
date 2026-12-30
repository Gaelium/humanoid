"""How likely an honest trial of these steps on fresh requests is to pass, and what a claim could show. Arithmetic on the finished lists, nothing is planned or run.

    python -m study16.design ARM[,ARM] BATCH ...      the chance of each arm to meet the ordinary bar of plant/plan7.json on 10, 20 and 40 fresh requests on which it acts
    python -m study16.design claim WON LOST           power of a two-sided sign test on 300, 450 and 600 requests, for these shares of requests won and lost

The model: a fresh request behaves like one of the open requests on which the arm acts, drawn with replacement, all four conditions of it together. The steps were found on these very requests, so a win counts
only with probability KEEP, and where it falls away the run is that of the base, press included. A loss always counts, and so does every press. KEEP: round 6 kept 12 of 23 as a first build and 18 of 23 at mid
when it went from development to unseen sets (STATUS.md, plant/candidate6.py), and the steps of round 7 won on fresh requests 1.5 to 3 times less than their studies, but for loft. .5 is the fair guess, .75 a kind one.
What it leaves out: runs lost on fresh requests that none of the open ones shows (study16/used.py found 4 in 168), and that a request on which over alone acts brings presses and no win.
"""
from collections import Counter
from math import comb
import sys

import numpy as np

from plant import candidate7

from . import lists

KEEP, TRIES = (1., .75, .5), 20000


def table(a, b):
    """(requests, conditions, 4): ok and hard of the base, ok and hard of the arm."""
    keys = sorted({k[:2] for k in b})
    return keys, np.array([[[a[(*k, c)]["ok"], candidate7.hard(a[(*k, c)]), b[(*k, c)]["ok"], candidate7.hard(b[(*k, c)])] for c in candidate7.CONDITIONS] for k in keys], dtype=bool)


def bar(x):
    """x: (tries, requests, conditions, 4) -> {line of the ordinary bar: met in each try}"""
    won, lost = x[..., 2] & ~x[..., 0], x[..., 0] & ~x[..., 2]
    w, l = won.sum(1), lost.sum(1)              # by condition: none, mid, firstbuild, firstbuild-high
    out = {"wins more than it loses at mid and firstbuild": w[:, 1] + w[:, 2] > l[:, 1] + l[:, 2], "loses none at none": l[:, 0] == 0, "at high not more lost than won": l[:, 3] <= w[:, 3],
           "above 10 N not more": x[..., 3].sum((1, 2)) <= x[..., 1].sum((1, 2))}
    return dict(out, all=np.logical_and.reduce([*out.values()]))


def chance(t, n, keep, rng):
    x = t[rng.integers(len(t), size=(TRIES, n))].copy()
    gone = (x[..., 2] & ~x[..., 0]) & (rng.random(x.shape[:-1]) >= keep)
    x[..., 2][gone], x[..., 3][gone] = x[..., 0][gone], x[..., 1][gone]
    return {k: float(v.mean()) for k, v in bar(x).items()}


def power(won, lost, n, level=.05):
    """Chance that a two-sided sign test over n pairs is significant in the right direction."""
    tail = lambda k, m: sum(comb(m, i) for i in range(k, m + 1)) / 2. ** m
    good = {m: next((k for k in range(m // 2 + 1, m + 1) if 2. * tail(k, m) <= level), m + 1) for m in range(n + 1)}
    rng = np.random.default_rng(16)
    w, l, _ = rng.multinomial(n, [won, lost, 1. - won - lost], size=200000).T
    return float(np.mean([k >= good[k + j] and k > j for k, j in zip(w.tolist(), l.tolist())]))


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    if what == "help":
        sys.exit(__doc__)
    if what == "claim":
        print(", ".join(f"{n} requests {power(float(given[0]), float(given[1]), n):.2f}" for n in (300, 450, 600)))
        sys.exit()
    old, got, rng = candidate7.stored(), lists.runs(*given), np.random.default_rng(16)
    for name in what.split(","):
        keys, t = table(old, lists.whole(name, got))
        print(f"{name}: {len(keys)} open requests on which it acts, {dict(Counter(old[(*k, 'none')]['task'] for k in keys))}")
        for keep in KEEP:
            for n in (10, 20, 40):
                z = chance(t, n, keep, rng)
                print(f"  wins kept {keep:.2f}, {n} requests: passes {z.pop('all'):.2f}; " + ", ".join(f"{k} {v:.2f}" for k, v in z.items()))
