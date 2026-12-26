"""Is controller B better than controller A? A paired answer on the same requests with the same hidden errors.

    python -m score.table compare A B [--condition firstbuild] [--rooms all] [--also C D] [--out X.json]

A and B are batches, files of results, or BATCH@NAME when a batch holds more than one controller (NAME as the table prints
it). --also adds further pairs, for example the other steps that were tried on dev150: Holm's correction then holds over all.
When one batch has more requests than the other, both are cut to the requests that both have, and the output says how many each had. A
job that failed is still a request that was run. Runs whose planner was patched in ("guarded here", score/closed.py) are refused.

Both sides are judged by one rule. Runs from before 23 December 2026, 13:00 UTC hold no list of hard hits (score/verdict.py), and when one side has
such a run among those that are compared, that rule is left out on both sides, in every comparison of the call, and the output says so.
python -m score.grazes scans an old batch, so that it can be judged by the new rule. In the same way the rules of 24 December 2026, on an article that was
pushed to its goal or let go too far from it and on a brush that was pressed too hard, count only when every run that is compared knows how its article was moved and pressed. An old batch has to run again for that.

--by gentle asks for more than the headline, on both sides alike: that no hand pressed the article above verdict.PRESS_N on what supports it (score/press.py). That
is a question of its own and no headline. It is refused when a run on either side does not know its presses, for not recorded is not zero. Without it one line says
what would remain on each side.

Name the condition before you look; the default is firstbuild, because "none" is close to its ceiling. The test is McNemar's,
exact and two-sided, on delivered with touch. The second test pools the named condition and those of conditions.MAIN that the two have in
common. The runs of one request share the plan, the direction of the offset and the noise, so its unit is the whole request: the exact
chance that random signs of the changes per request add up to at least the change that was seen. Refused, failed and crashed runs are
failures. The sign test comes from fable/report.py. Study runs (score/verdict.py, STUDY RUNS) are refused; --allow study lets them in, and the answer then says that it is no headline. A condition that some request lacks on one side is left out for all, and the output says so.

The 95% interval of the difference is Tango's score interval for paired counts (Statistics in Medicine 17, 1998): it never is empty, also
when no request changed. ``coverage`` adds up exactly how often it holds the true difference. With 5 to 40% of the requests changing
and six splits of gains and losses each, that is 93.0 to 99.8% at 30 requests, 93.4 to 99.0% at 60 and 93.6 to 96.0% at 150. With
requests that are not alike (15 tasks of different difficulty, 5000 drawn trials for each of 24 invented worlds and size) it was 94.6 to
98.0%. The interval before 23 December, a bootstrap inside each task and cell, held it in 343 of 400 trials of a separate audit at 150.

That interval and McNemar's p answer for more requests of these 15 tasks in this mix. A step that helps with one task only can look sure
there and say little about other household tasks. ``over_tasks`` answers that: it draws whole tasks again, 100,000 times, and "p by task" is
the chance of random signs of the net change per task. In invented worlds, with 15 new tasks drawn 1500 times, 2, 4 or 10 requests each and a
step that helps with a part of the tasks, it held the true difference in 92.5 to 99.5% of the trials; the interval of independent requests
in 50 to 99%. A separate check with 28 worlds of its own found 90 to 97% in 24 of them and only 77 to 79% in the 4 in which a step helps one or two
tasks: with 15 tasks it is too narrow there, and the output says when no more than two tasks changed. For the rates of score/table.py it held the truth in 94 to 96% where 50 or 70% are delivered on average, but in 87 to 100% at
90%: near the ceiling it can still be too narrow. Where all runs of all tasks were delivered it is a one-sided bound, see ``over_tasks``.

``detectable`` says how large a true difference has to be for McNemar's test to find it (p < 0.05) in 80% of such comparisons, when as many
requests change as here. It is printed for DEV requests, so that nobody takes "no difference found" for "no difference".
"""
import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np
from scipy.special import stdtrit

from fable.report import sign_test

from . import controllers, verdict
from .conditions import MAIN as MAIN_CONDITIONS

MAIN = "firstbuild"
DEV = (60, 150)                 # requests of the comparisons that are planned
Z = 1.959963984540054
DRAWS = 100000


def over_tasks(counts, sizes, inside, least=-1.):
    """95% interval of sum(counts) / sum(sizes), one entry per task, when whole tasks are drawn again. The deviations are widened for the small
    number of tasks (1.13 times with 15: n - 1, and Student's t instead of the normal), and it never gets narrower than ``inside``, the
    interval of independent requests: where all tasks do alike the draws see nothing. ``least``: the lowest possible value, 0 for a rate, -1 for a
    difference. A rate of n of n, or 0 of n, gets the one-sided bound of tasks that either work or don't: that share of working tasks that shows
    15 of 15 in 2.5% of the draws. None with fewer than two tasks."""
    counts, sizes = np.asarray(counts, dtype=float), np.asarray(sizes, dtype=float)
    n = len(counts)
    if n < 2:
        return None
    if least == 0. and counts.sum() in (0., sizes.sum()):
        edge = .025 ** (1. / n)
        return (min(edge, float(inside[0])), 1.) if counts.sum() else (0., max(1. - edge, float(inside[1])))
    at, drawn = counts.sum() / sizes.sum(), np.random.default_rng(n).integers(n, size=(DRAWS, n))
    off = (counts[drawn].sum(axis=1) / sizes[drawn].sum(axis=1) - at) * np.sqrt(n / (n - 1)) * stdtrit(n - 1, .975) / Z
    low, high = np.clip(at + np.quantile(off, (.025, .975)), least, 1.)
    return min(float(low), float(inside[0])), max(float(high), float(inside[1]))


def runs_of(name, allow=()):
    """{(set, index): {condition: run}} of the one controller that ``name`` stands for."""
    from . import table
    batch, _, who = name.partition("@")
    runs, _ = table.load([batch], allow)
    names = sorted({table.who(r) for r in runs})
    if who and who not in names or not who and len(names) != 1:
        raise ValueError(f"{name}: say which controller, {batch}@NAME, of {names}")
    out, mine = defaultdict(dict), [r for r in runs if table.who(r) == (who or names[0])]
    if here := sum(r["metrics"].get("closed") == controllers.HERE for r in mine):
        raise ValueError(f"{name}: the planner of {here} of {len(mine)} runs was patched in and ran in the scorer's process, beside what is hidden ({controllers.HERE}). "
                         "Such runs are not compared. Name the planner in score.controllers.WHERE and run them again")
    for r in mine:
        out[r["request"]["set"], r["request"]["index"]][r["condition"]["name"]] = r
    if table.unfinished([batch]):
        raise ValueError(f"{batch} is not finished")
    return dict(out)


def signs(changes):
    """Exact two-sided p of the sum of whole numbers when each sign is a coin toss (a permutation test on whole requests)."""
    chance = {0: 1.}
    for d in filter(None, changes):
        after = defaultdict(float)
        for s, p in chance.items():
            after[s + d] += p / 2
            after[s - d] += p / 2
        chance = after
    return min(1., sum(p for s, p in chance.items() if abs(s) >= abs(sum(changes))))


def _score(d, n, gains, losses):
    """Tango's statistic for the difference d of the two rates, falling in d."""
    a, b, c = 2. * n, -gains - losses + (2. * n - gains + losses) * d, -losses * d * (1. - d)
    q = (np.sqrt(np.maximum(b * b - 4. * a * c, 0.)) - b) / (2. * a)
    spread = n * (2. * q + d * (1. - d))
    return (gains - losses - n * d) / np.sqrt(np.maximum(spread, 1e-300))


def interval(n, gains, losses, z=Z):
    """95% score interval of (gains - losses) / n. Takes arrays too. -> (low, high)"""
    gains, losses = np.asarray(gains, dtype=float), np.asarray(losses, dtype=float)
    at, out = (gains - losses) / n, []
    for end, sign in ((-1., 1.), (1., -1.)):
        inside, outside = at.copy(), np.full_like(at, end)
        for _ in range(60):                         # the statistic is within z inside and beyond it outside
            half = .5 * (inside + outside)
            within = sign * _score(half, n, gains, losses) <= z
            inside, outside = np.where(within, half, inside), np.where(within, outside, half)
        out.append(inside)
    return out[0], out[1]


def _chances(n, p):
    """[chance of k of n], k = 0..n."""
    k = np.arange(n + 1)
    logs = np.concatenate(([0.], np.cumsum(np.log(np.arange(1, n + 1)))))
    with np.errstate(divide="ignore", invalid="ignore"):
        x = logs[n] - logs[k] - logs[n - k] + np.where(k > 0, k * np.log(p), 0.) + np.where(k < n, (n - k) * np.log1p(-p), 0.)
    return np.exp(x)


def coverage(n, gain, loss):
    """Exact chance that the interval of n requests holds the true difference, when each is gained or lost with these chances."""
    changed, total = _chances(n, gain + loss), 0.
    for m in range(n + 1):
        if changed[m] > 1e-12:
            g = np.arange(m + 1)
            low, high = interval(n, g, m - g)
            total += changed[m] * _chances(m, gain / (gain + loss))[(low <= gain - loss + 1e-12) & (high >= gain - loss - 1e-12)].sum()
    return float(total)


def power(n, changing, difference):
    """Exact chance that McNemar's test gives p < 0.05 when ``changing`` of the requests change and the true difference is this."""
    chance, total = _chances(n, changing), 0.
    for m in range(n + 1):
        if chance[m] > 1e-12:
            sure = np.array([sign_test(g, m - g) < .05 for g in range(m + 1)])
            total += chance[m] * _chances(m, .5 * (1. + difference / changing))[sure].sum()
    return float(total)


def detectable(n, changing):
    """Smallest true difference that is found in 80% of comparisons of n requests. With fewer changes than that difference
    all of them must go one way, and then the difference is the rate of change itself."""
    low, high = 0., 1.
    for _ in range(20):
        half = .5 * (low + high)
        low, high = (low, half) if power(n, max(changing, half), half) >= .8 else (half, high)
    return high


def same_errors(a, b):
    """The two runs met the same request, the same hidden seeds and the same condition, or this says what differs."""
    x, y = a["request"], b["request"]
    differ = [k for k in ("start", "offset") if x[k] != y[k]]
    differ += [k for k in ("seed", "salt") if None not in (x[k], y[k]) and x[k] != y[k]]    # a job that failed may not know them
    known = all(None not in z["condition"].values() for z in (a, b))
    return differ + ["condition"] * (known and a["condition"] != b["condition"])


RULES = ("before hard hits counted", "hard hits count, pushes don't", "hard hits and pushes count")       # verdict.rules


def judged(r, rule=verdict.NOW, by="touch"):
    """Did this run win? ``by`` "gentle": the headline, and no press above the limit. A run that does not know its presses must not come here then."""
    return verdict.headline(r, rule=rule) and (by == "touch" or verdict.press_N(r) <= verdict.PRESS_N)


def pair(a, b, condition=MAIN, rooms="all", rule=verdict.NOW, by="touch"):
    """``a``, ``b``: from runs_of. ``rule``: by these rules and no newer ones (verdict.rules); older ones are taken anyway when a run that is compared lacks what a
    newer one asks for. Raises ValueError when they cannot be paired."""
    had, both = [len(a), len(b)], a.keys() & b.keys()
    if not both:
        raise ValueError(f"The two have no request in common: {len(a)} in the first, {len(b)} in the second")
    a, b = ({k: z[k] for k in both} for z in (a, b))
    wanted = {*MAIN_CONDITIONS, condition}
    conditions = set.intersection(*(set(x) for z in (a, b) for x in z.values())) & wanted
    if condition not in conditions:
        raise ValueError(f"{condition} was not run for every request by both")
    dropped = {n: [sum(n not in x for x in z.values()) for z in (a, b)] for n in sorted(wanted - conditions) if any(n in x for z in (a, b) for x in z.values())}
    for k in a:
        for n in conditions:
            if differ := same_errors(a[k][n], b[k][n]):
                raise ValueError(f"Request {k}, {n}: the two runs differ in {', '.join(differ)}")
    keys = [k for k in sorted(a) if rooms == "all" or (rooms == "familiar") == a[k][condition]["request"]["familiar"]]
    if not keys:
        raise ValueError(f"The {len(both)} requests that the two have in common include none in {rooms} rooms")
    ran = [[z[k][n] for k in keys for n in conditions if z[k][n]["executed"]] for z in (a, b)]
    lack = [[sum(not verdict.knows_hits(r) for r in rs), len(rs)] for rs in ran]
    unmoved = [[sum(not verdict.knows_way(r) for r in rs), len(rs)] for rs in ran]
    rule = min([rule, *(verdict.rules(r) for rs in ran for r in rs)])
    blind = [[sum(not verdict.knows_press(r) for r in rs), len(rs)] for rs in ran]
    if by == "gentle" and any(n for n, _ in blind):
        raise ValueError("How hard the article was pressed is not recorded for " + " and ".join(f"{n} of {of} executed runs of the {side}" for side, (n, of) in zip(("first", "second"), blind) if n)
                         + ", so the two cannot be compared by it. Not recorded is not zero: run them again with the scorer of today")
    won = lambda r: judged(r, rule, by)
    row = lambda k, n: dict({x: a[k][n]["request"][x] for x in ("task", "cell")}, seed=k, old=won(a[k][n]), new=won(b[k][n]))
    main, pooled = [row(k, condition) for k in keys], [row(k, n) for k in keys for n in sorted(conditions)]
    gains, losses = ([r for r in main if r["new"] != r["old"] and r["new"] == up] for up in (True, False))
    change = [sum(r["new"] - r["old"] for r in pooled if r["seed"] == k) for k in keys]
    tasks = {t: [r["new"] - r["old"] for r in main if r["task"] == t] for t in dict.fromkeys(r["task"] for r in main)}
    net, inside = [sum(x) for x in tasks.values()], [float(x) for x in interval(len(keys), len(gains), len(losses))]
    wide = over_tasks(net, [len(x) for x in tasks.values()], inside)
    where = defaultdict(lambda: [0, 0])
    for i, rs in enumerate((gains, losses)):
        for r in rs:
            where[r["task"], "familiar" if r["cell"] in ("same", "item") else "unfamiliar"][i] += 1
    soft = None if any(n for n, _ in blind) else [[judged(z[k][condition], rule, "gentle") for k in keys] for z in (a, b)]
    soft = soft and dict(a=sum(soft[0]), b=sum(soft[1]), gains=sum(y and not x for x, y in zip(*soft)), losses=sum(x and not y for x, y in zip(*soft)))
    taken, moved = ([sum(verdict.headline(r, rule=n - 1) and not verdict.headline(r, rule=n) for r in rs) for rs in ran] for n in (1, 2))
    return dict(condition=condition, rooms=rooms, by=by, study=any(verdict.study(z[k][n]) for z in (a, b) for k in keys for n in conditions), assumes=[sorted({x for k in keys for n in conditions for x in controllers.assumes(z[k][n]["options"], z[k][n]["controller"])}) for z in (a, b)], press_limit_N=verdict.PRESS_N, press_unknown=blind, gentle=soft, rule=RULES[rule], without_hits=lack, without_way=unmoved, taken_by_hits=taken if rule else None, taken_by_way=moved if rule == verdict.NOW else None, dropped=dropped,
                tasks_changed=sum(any(r["new"] != r["old"] for r in main if r["task"] == t) for t in tasks), had=had, both=len(both), n=len(keys), a=sum(r["old"] for r in main), b=sum(r["new"] for r in main), gains=len(gains),
                losses=len(losses), p=sign_test(len(gains), len(losses)), ci95_points=[round(100. * x, 1) for x in inside],
                tasks=len(tasks), tasks95_points=wide and [round(100. * x, 1) for x in wide], tasks_p=signs(net),
                changing=(len(gains) + len(losses)) / len(keys), detectable={n: round(100. * detectable(n, (len(gains) + len(losses)) / len(keys)), 1) for n in sorted({*DEV, len(keys)})},
                conditions=sorted(conditions), pooled_change=sum(change), pooled_runs=len(pooled), better=sum(d > 0 for d in change),
                worse=sum(d < 0 for d in change), pooled_p=signs(change), where={f"{t}, {r}": v for (t, r), v in sorted(where.items())},
                gained=[r["seed"][1] for r in gains], lost=[r["seed"][1] for r in losses])


def holm(ps):
    """Holm's step-down adjustment, in the order given."""
    out, worst = [0.] * len(ps), 0.
    for i, k in enumerate(sorted(range(len(ps)), key=ps.__getitem__)):
        worst = out[k] = max(worst, min(1., (len(ps) - i) * ps[k]))
    return out


def text(z):
    cut = [f"  CUT to the requests that both have: the first had {z['had'][0]}, the second {z['had'][1]}, {z['both']} are in both"] if z["had"] != [z["both"]] * 2 else []
    lack = " and ".join(f"the {side} has no list of them for {n} of {of} executed runs" for side, (n, of) in zip(("first", "second"), z["without_hits"]) if n)
    limit = f"{verdict.HIT_N:g} N"
    rule = (f"  HARD HITS LEFT OUT ON BOTH SIDES, because {lack or 'another comparison of this call has runs without a list of them'}: hits above {limit} without 20 ms of contact in one piece cost neither side the headline here"
            if z["taken_by_hits"] is None else f"  hits above {limit}, however short, count on both sides: they took {z['taken_by_hits'][0]} runs from the first and {z['taken_by_hits'][1]} from the second")
    unmoved = " and ".join(f"{n} of {of} executed runs of the {side} don't know how the article came to its place or how hard it was pressed" for side, (n, of) in zip(("first", "second"), z["without_way"]) if n)
    way = (f"  hits above {limit} apart, both sides are judged by the rules before 24 December 2026, because {unmoved or 'another comparison of this call has such runs'}: PUSHES LEFT OUT ON BOTH SIDES"
           if z["taken_by_way"] is None else f"  an article pushed to its goal or let go more than {verdict.OFF_MM:g} mm from it and a brush pressed above {verdict.TOOL_N:g} N count on both sides: they took {z['taken_by_way'][0]} runs from the first and {z['taken_by_way'][1]} from the second")
    gone = [f"  NOT POOLED: {n}, which {x} of {z['both']} requests lack in the first and {y} in the second" for n, (x, y) in z["dropped"].items()]
    few = [f"  only {z['tasks_changed']} of {z['tasks']} tasks changed: the interval over tasks is too narrow then (it held the truth in 77 to 79% of trials, not in 95)"] if z["tasks95_points"] and 0 < z["tasks_changed"] < 3 else []
    out = [f"{z['names'][0]} against {z['names'][1]}, simulated, {z['rooms']} rooms, delivered with touch" + f" AND NO PRESS ABOVE {z['press_limit_N']:g} N, which is not the headline" * (z["by"] == "gentle"), *["  STUDY RUNS, NO SCORES: this comparison is in no headline (score/verdict.py)"] * z["study"], *(f"  ASSUMED in the {side}: {x}" for side, xs in zip(("first", "second"), z["assumes"]) for x in xs), rule, *([way] if z["taken_by_hits"] is not None else []), *cut,
           f"  {z['condition']} (named beforehand): {z['a']}/{z['n']} -> {z['b']}/{z['n']}, {z['gains']} gained, {z['losses']} lost, McNemar p = {z['p']:.4f}"
           + (f", after Holm over {z['comparisons']} comparisons p = {z['p_holm']:.4f}" if z["comparisons"] > 1 else "")
           + f"; difference {100 * (z['b'] - z['a']) / z['n']:+.1f} points, 95% {z['ci95_points'][0]:+.1f} to {z['ci95_points'][1]:+.1f}",
           *([] if z["by"] == "gentle" else [f"  without the runs in which a hand pressed the article above {z['press_limit_N']:g} N on what supports it: {x['a']}/{z['n']} -> {x['b']}/{z['n']}, {x['gains']} gained, {x['losses']} lost (--by gentle for the whole test)"]
             if (x := z["gentle"]) else [f"  press not recorded for {z['press_unknown'][0][0]} of {z['press_unknown'][0][1]} executed runs of the first and {z['press_unknown'][1][0]} of {z['press_unknown'][1][1]} of the second"]),
           f"  if whole tasks are drawn again ({z['tasks']} tasks): 95% {z['tasks95_points'][0]:+.1f} to {z['tasks95_points'][1]:+.1f}, p by task = {z['tasks_p']:.4f}" if z["tasks95_points"]
           else "  one task only: this says nothing about other tasks", *few,
           f"  all {len(z['conditions'])} conditions ({', '.join(z['conditions'])}), whole requests as the unit: {z['pooled_change']:+d} of {z['pooled_runs']} runs, "
           f"{z['better']} requests better, {z['worse']} worse, p = {z['pooled_p']:.4f}", *gone]
    out += [f"  {100 * z['changing']:.0f}% of the requests changed. At that rate a true difference is found (p < 0.05) in 80% of comparisons only from "
            + ", ".join(f"{d:.0f} points with {n} requests" for n, d in z["detectable"].items())]
    out += [f"    {k:24s}{g} gained, {l} lost" for k, (g, l) in z["where"].items()]
    return "\n".join([*out, f"    requests gained {z['gained']}, lost {z['lost']}"])


def main(argv):
    from . import table
    ap = argparse.ArgumentParser(prog="score.table compare", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("a")
    ap.add_argument("b")
    ap.add_argument("--also", nargs=2, action="append", default=[], metavar=("C", "D"))
    ap.add_argument("--condition", default=MAIN)
    ap.add_argument("--rooms", default="all", choices=("all", "familiar", "unfamiliar"))
    ap.add_argument("--by", default="touch", choices=("touch", "gentle"), help="gentle: a press above the limit fails a run too, on both sides")
    ap.add_argument("--allow", default="", help=f"kinds of odd rows to let in, of {','.join(table.ODD)}")
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    names = [(a.a, a.b), *map(tuple, a.also)]
    try:
        given = [[runs_of(x, a.allow.split(",")) for x in two] for two in names]
        done = [pair(*two, a.condition, a.rooms, by=a.by) for two in given]
        rule = min(RULES.index(z["rule"]) for z in done)        # one rule for the whole call
        done = [z if z["rule"] == RULES[rule] else pair(*two, a.condition, a.rooms, rule=rule, by=a.by) for z, two in zip(done, given)]
        done = [dict(z, names=two, comparisons=len(names)) for z, two in zip(done, names)]
    except ValueError as error:
        raise SystemExit(str(error))
    for z, p in zip(done, holm([z["p"] for z in done])):
        z["p_holm"] = p
    print("\n\n".join(map(text, done)))
    if a.out:
        a.out.parent.mkdir(parents=True, exist_ok=True)
        a.out.write_text(json.dumps(dict(simulated=True, comparisons=done), indent=1) + "\n")
