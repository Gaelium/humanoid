"""The plan of a claim about candidate 8 (plant/candidate8.py) against round 6 (plant/candidate6.py), camera, on once sets that nobody has drawn. A PLAN AS DATA: nothing of it is run, no set is drawn or named here,
and it is worth nothing before the gate has been read. Whether there is a claim, on how many sets and with which names the lead decides. Everything simulated.

    python -m plant.claimed8 say                        the sentence of the claim, for --say, with the number of requests: say 450 or say 600
    python -m plant.claimed8 jobs SET                   its list for one set, 300 jobs, once the lead has a name for it. It asks nothing of the request sets
    python -m plant.claimed8 size [again]               the chance of each comparison by the trials on fresh requests, or by the same requests with other hidden errors
    python -m plant.claimed8 size open BATCH TURNED     the same by the two lists of the gate, once they have finished. Those sets are known to the authors, so this is the brighter figure
    python -m plant.claimed8 write                      plant/claim8.json: all of the plan, with the chances by both lists of the trials

What is still to be done before a set is drawn: a reader in the way of plant/claimed6.py, which refuses what that one refuses; one agent who wrote neither reads plan and reader; the lead freezes a commit.

HOW THE CHANCE IS RECKONED. Nobody has run candidate 8 against round 6 on fresh requests: each step has its own trial against the arm without it. So a request of a new set is put together. Its task is one of 15, each as
often. With the share of the fresh requests that had no plan (3 of 59) nothing changes. Else it changes as one of the 56 requests of the trial of sight did, drawn with equal chances, a shelf as none; and where a step of
round 7 or bins acts, with the share that its trial found among the requests looked at, it changes as one of the requests of that trial as well. Two changes add up to one at most. "As counted" takes these shares as true.
"Two thirds" takes away so many wins of each comparison that the gain is two thirds of it. "Unsure" draws the shares themselves again each time, as the few requests of the trials allow (Bayesian bootstrap): that is the
fairest of the three. "alone": the test of that comparison comes out in favour of candidate 8. "in order": it and all before it do, so that it is claimed.
"""
import json
from pathlib import Path
import sys

import numpy as np

from score import compare

from . import candidate8, trial7, trial8

FILE = Path(__file__).resolve().parent / "claim8.json"
EACH, SETS = 150, (3, 4)                    # requests of a once set, and how many sets are reckoned: 450 and 600 requests
LEVEL = .05
ORDER = (("firstbuild", "delivered with touch"), ("firstbuild-turned", "delivered with touch"), ("firstbuild", "delivered with touch and no press above 10 N"), ("mid", "delivered with touch"))
TARGETS = {450: dict(mid=405, firstbuild=382), 600: dict(mid=540, firstbuild=510)}          # of the brief for 450 requests. For 600 the same shares, 90 and 85%, rounded by the writer of this plan
CONDITIONS = [*candidate8.CONDITIONS, *candidate8.TURNED.values()]
SIDES = dict(round6=candidate8.ARMS["r6"], candidate=candidate8.ARMS["r8"])
RULES = [
    "Nobody reads a set before all of them have finished, with no tool.",
    "A job without a result after one retry counts against the candidate: not delivered if it is the candidate's, delivered if it is round 6's, in each of its conditions and in every column.",
    "A program that breaks inside a finished job is a failure of its side. It is named, and the comparisons are printed a second time as if those of round 6 had delivered.",
    "Every request that is lost against round 6 is named with its cause.",
    "Beside each number: simulated, one generator of rooms, what sight and reread take for granted, 22 N on round articles, 11 N on dishes, 16 N on bins, 20 N on cartons, nothing can break, and the count with the turned camera.",
    "Reported as reached or missed and no test: the targets, and whether delivered runs above 10 N are not more than those of round 6 over the four conditions with the moved camera. Everything else is secondary."]
STEPS = dict(dry="palmbrush", carton="handoff", loft="scrubber", bins="bin")         # the other steps that changed a run on fresh requests, and the one task on which each acts
TASKS = 15
DRAWS, SEED = 20000, 8


def say(requests):
    return (f"New once sets read together, {requests} requests, camera controller, body outboard155, common hand broad, two-sided sign test (McNemar exact) over the {requests} pairs of each comparison, level 5 percent, candidate 8 "
            "against the candidate of round 6, in this fixed order; the first comparison that is not significant, or is significant the wrong way round, ends the list, and what stands behind it is not claimed: "
            + "; ".join(f"({n}) {c}, {what}" for n, (c, what) in enumerate(ORDER, 1)) + ". firstbuild-turned has the same errors at the article as firstbuild, from a camera that is turned and not moved. "
            f"The targets, mid at least {TARGETS[requests]['mid']} and firstbuild at least {TARGETS[requests]['firstbuild']} of {requests}, are reported as reached or missed and are no test. Everything else is reported beside it as secondary and never as the claim.")


def jobs(name):
    """Round 6 runs with the turned camera as well. Both cameras give it the same picture, but then the claim need not rest on that."""
    for index in range(EACH):
        for side in SIDES.values():
            yield dict(set=name, index=index, controller="camera", conditions=CONDITIONS, contacts="all", **side)


# --- the chances ----------------------------------------------------------------------------------------
def changes(a, b):
    """[[+1, 0 or -1 for each comparison of ORDER], ...] of the requests of two arms."""
    from score import verdict
    good = lambda r, what: r["ok"] and not ("no press" in what and (r["press"] or 0.) > verdict.PRESS_N)
    base = {v: c for c, v in candidate8.TURNED.items()}
    at = lambda side, k, c: side.get((*k, c)) or side[(*k, base[c])]                 # an arm without a second look has run once for both cameras
    return [[good(at(b, k, c), what) - good(at(a, k, c), what) for c, what in ORDER] for k in sorted({k[:2] for k in b})]


def trials(kind="first"):
    """{step: (how many fresh requests were looked at, how many had no plan, changes of those that ran)}"""
    out = {}
    for step, tool in dict(sight=trial8, bins=trial8, dry=trial7, carton=trial7, loft=trial7).items():
        z = tool.known(step)
        out[step] = z["looked"], z["refused"]["b"], changes(*tool.rows(step, z["batch"] if kind == "first" else z["again"]["batch"], kind))
    return out


CELLS = np.array(np.meshgrid(*[[-1, 0, 1]] * len(ORDER), indexing="ij")).reshape(len(ORDER), -1).T         # every way in which a request can change
where = lambda x: ((np.asarray(x) + 1) * 3 ** np.arange(len(ORDER))[::-1]).sum(axis=-1)
SUM = where(np.clip(CELLS[:, None] + CELLS[None], -1, 1))                                                    # two changes of one request


def shares(z, rng=None):
    """The share of each of CELLS among the requests of a new set. rng: with the shares of the trials drawn again."""
    def cells(some):
        weight = rng.dirichlet(np.ones(len(some))) if rng else np.full(len(some), 1 / len(some))
        return np.bincount(where(some), weight, len(CELLS))
    part = lambda k, n: rng.beta(k + .5, n - k + .5) if rng else k / n
    still = np.eye(len(CELLS))[where([0] * len(ORDER))]
    looked, refused, some = z["sight"]
    none = part(refused, looked)
    sight, out = (1 - none) * cells(some) + none * still, still / TASKS                                      # the last one is the shelf
    for step in STEPS:
        looked, _, some = z[step]
        acts = part(len(some), looked)
        both = np.bincount(SUM.ravel(), np.outer(sight, cells(some)).ravel(), len(CELLS))
        out = out + ((1 - acts) * sight + acts * both) / TASKS
    return out + (TASKS - 1 - len(STEPS)) / TASKS * sight


def rates(p):
    """[(share won, share lost)] for each comparison."""
    return [(float(p[CELLS[:, n] > 0].sum()), float(p[CELLS[:, n] < 0].sum())) for n in range(len(ORDER))]


def comes_out(n):
    """table[won, lost]: is this significant in favour of the candidate, of n requests? Up to 200 changes, which is far more than there are."""
    most = min(n, 200) + 1
    return np.array([[w > l and compare.sign_test(w, l) < LEVEL for l in range(most)] for w in range(most)])


def chance(draw, n, less=1.):
    """draw(rng) gives shares. less: so much of each gain is left -> [(alone, in order)] for each comparison"""
    rng, table, alone, order = np.random.default_rng(SEED), comes_out(n), np.zeros(len(ORDER)), np.zeros(len(ORDER))
    for _ in range(DRAWS):
        p = draw(rng)
        got, still = rng.multinomial(n, p / p.sum()), True
        for k, (w, l) in enumerate(rates(p)):
            won, lost = got[CELLS[:, k] > 0].sum(), got[CELLS[:, k] < 0].sum()
            if less < 1 and w > l:
                won = rng.binomial(won, (less * (w - l) + l) / w)
            good = table[min(won, 200), min(lost, 200)]
            still &= good
            alone[k] += good
            order[k] += still
    return [(round(float(a) / DRAWS, 2), round(float(b) / DRAWS, 2)) for a, b in zip(alone, order)]


def size(kind="first", *batches):
    """-> dict(of what, rates, exact, chances)"""
    if kind == "open":
        gate = {**candidate8.results(batches[0], candidate8.full())["r8"], **candidate8.results(batches[1], candidate8.turned())["r8"]}
        some = changes(candidate8.candidate7.stored(), gate)
        weights = lambda rng: np.bincount(where(some), rng.dirichlet(np.ones(len(some))) if rng else np.full(len(some), 1 / len(some)), len(CELLS))
        count = {"the four open sets, which the authors know": dict(looked=len(some), won=[sum(x[n] > 0 for x in some) for n in range(len(ORDER))], lost=[sum(x[n] < 0 for x in some) for n in range(len(ORDER))])}
    else:
        z = trials(kind)
        weights = lambda rng: shares(z, rng)
        count = {k: dict(looked=v[0], no_plan=v[1], ran=len(v[2]), won=[sum(x[n] > 0 for x in v[2]) for n in range(len(ORDER))], lost=[sum(x[n] < 0 for x in v[2]) for n in range(len(ORDER))]) for k, v in z.items()}
    p, out = weights(None), {}
    for n in (EACH * k for k in SETS):
        exact = [compare.power(n, w + l, w - l) if w + l else 0. for w, l in rates(p)]
        out[n] = {"as counted": chance(lambda rng: p, n), "two thirds": chance(lambda rng: p, n, 2 / 3), "unsure": chance(weights, n)}
        if any(abs(a[0] - b) > .01 + 2 / DRAWS ** .5 for a, b in zip(out[n]["as counted"], exact)):
            raise ValueError(f"The drawn chances {out[n]['as counted']} are not the exact ones {exact}")
    return dict(counts=count, of_1000=[dict(won=round(1e3 * w, 1), lost=round(1e3 * l, 1)) for w, l in rates(p)], chances=out)


def show(z):
    for k, v in z["counts"].items():
        print(f"{k}: {v}")
    for n, some in z["chances"].items():
        print(f"\n{n} requests: chance that the comparison comes out alone / in the fixed order")
        for k, (c, what) in enumerate(ORDER):
            r = z["of_1000"][k]
            print(f"  ({k + 1}) {c}, {what}: of 1,000 requests {r['won']:g} won and {r['lost']:g} lost; " + ", ".join(f"{name} {x[k][0]:.2f} / {x[k][1]:.2f}" for name, x in some.items()))


def plan():
    return dict(about="The plan of a claim about candidate 8 against round 6, camera. NOT RUN, no set is drawn or named. Written by plant/claimed8.py, which says how the chances are reckoned. Everything simulated",
                only_if="every bar of the gate is met (plant/candidate8.py, read gate) and the lead wants the claim", sides=SIDES, order=[dict(number=n, condition=c, column=what, candidate="candidate", against="round6") for n, (c, what) in enumerate(ORDER, 1)],
                test="sign test by request (McNemar exact), two-sided, 5 percent, in this order; the first that is not significant, or is significant the wrong way round, ends the list",
                sets={str(EACH * k): dict(sets=k, requests=EACH * k, names=None, jobs=2 * EACH * k, runs=2 * EACH * k * len(CONDITIONS), say=say(EACH * k), targets=TARGETS[EACH * k]) for k in SETS},
                job=dict(entry="score.run:one", timeout=7200, conditions=CONDITIONS, contacts="all"), rules=RULES,
                chance_of_the_brief={"450": ["99% or more", "97 or 71%", "not reckoned", "74 to 87, or 31%"], "600": ["99% or more", "99 or 84%", "not reckoned", "86 to 95, or 42%"], "of": "a candidate with near, nearer and both as well, by development counts, and by two thirds of them"},
                chance_by_fresh_trials=size("first"), chance_by_the_same_requests_with_other_errors=size("again"),
                missing=["the gate", "a reader", "a separate reading of plan and reader", "a frozen commit", "the sets, which only the lead draws and opens"])


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    if what == "say":
        print(say(int(given[0])))
    elif what == "jobs":
        for job in jobs(*given):
            print(json.dumps(job))
    elif what == "size":
        show(size(*given))
    elif what == "write":
        FILE.write_text("{\n" + ",\n".join(f" {json.dumps(k)}: {json.dumps(v)}" for k, v in plan().items()) + "\n}\n")
    else:
        print(__doc__)
