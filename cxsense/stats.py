"""Descriptive intervals for fixed, matched development panels."""
from collections import defaultdict
import math

import numpy as np


def wilson(k, n):
    if not 0 <= k <= n or n <= 0:
        raise ValueError("Require 0 <= successes <= trials and at least one trial")
    z = 1.95996398454
    p = k / n
    top = p + z**2 / (2*n)
    margin = z * math.sqrt(p*(1-p)/n + z**2/(4*n*n))
    return [round((top + s * margin) / (1 + z**2/n), 4) for s in (-1, 1)]


def paired(after, before):
    """Keys are (task, cell, ...). Resample whole tasks with all their cells paired.

    A G8 panel has one draw per task and cell, with shared seeds. This interval
    describes sensitivity to task mix conditional on these scenes, not an
    independent draw from a distribution of homes.
    """
    if not after or set(after) != set(before):
        raise ValueError("Expected nonempty, exactly matched request keys")
    grouped = defaultdict(list)
    gain = loss = 0
    for key in sorted(after):
        delta = int(after[key]) - int(before[key])
        gain += delta == 1
        loss += delta == -1
        grouped[key[0]].append(delta)
    interval = None
    if len(grouped) >= 2:
        values = np.array([[sum(ds), len(ds)] for ds in grouped.values()])
        rng = np.random.default_rng(393)
        sums, totals = values[rng.integers(len(values), size=(10000, len(values)))].sum(axis=1).T
        interval = np.round(np.quantile(sums/totals*100, [.025, .975]), 2).tolist()
    n, k = len(after), sum(after.values())
    return dict(n=n, before=sum(before.values()), after=k, gains=gain, losses=loss,
                after_wilson95=wilson(k, n), delta_pp=round(100*(gain-loss)/n, 2),
                task_mix95_pp=interval)


def elapsed(samples):
    a = np.asarray(samples, float)
    if not len(a) or not np.isfinite(a).all() or np.any(a < 0):
        raise ValueError("Missing or invalid times")
    return dict(median=round(float(np.median(a)), 4),
                p95=round(float(np.quantile(a, .95)), 4), maximum=round(float(a.max()), 4))
