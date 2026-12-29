"""Round 7, step 0: does the merge of the four studies change anything while every new switch is off? Whole records against the stored rows of the lists of round 6. Simulated.

    python -m plant.same7 jobs            30 jobs, entry score.run:one
    python -m plant.same7 check BATCH     every run against the stored one, in every field but the clock of the computer. Exit 1 if one differs or is missing

THE RULE, written down on 29 December 2026 before any of these jobs ran. Camera: of each of the 15 tasks the request of the four open sets with the smallest sha256("round7|same|SET|INDEX"), then
of all others the 5 smallest. Candidate of round 6. Exact room: of all 600 requests the 10 with the smallest sha256("round7|same known|SET|INDEX"). Candidate of round 4. Conditions none, mid,
firstbuild, firstbuild-high. Nothing about a plan or a result goes into it.
"""
import hashlib
import json
import sys

from robot.home_layout import FULL

from . import candidate, candidate6

SETS = "dev150", "once01", "once02", "once03"
STORED = dict(camera=dict(dev150="p3j-r6", once01="p3j-r6", once02="once02-r6", once03="once03-r6"), known=dict(dev150="p3h-r4", once01="once01-r4", once02="once02-r6", once03="once03-r6"))
CLOCK = {"plan_s", "sim_s", "metrics.step_max_ms", "metrics.step_max_at", "metrics.steps_s", "metrics.make_s"}      # wall time of this computer, as in score/regress.py
NUMBER = {"request.claim"}          # the number of the claim for which once02 and once03 were opened. They are open now, and a job names none


def drawn():
    """-> [(controller, set, index)]"""
    order = lambda word: sorted(((name, i) for name in SETS for i in range(150)), key=lambda k: hashlib.sha256(f"round7|{word}|{k[0]}|{k[1]}".encode()).hexdigest())
    pool = order("same")
    first = [next(k for k in pool if k[1] % len(FULL) == j) for j in range(len(FULL))]
    return [("camera", *k) for k in first + [k for k in pool if k not in first][:5]] + [("known", *k) for k in order("same known")[:10]]


def job(controller, name, index):
    return dict(set=name, index=index, controller=controller, conditions=candidate.CONDITIONS, contacts="all", options=candidate.OPTIONS, planner=candidate6.PLANNER[controller])


def leaves(x, at=""):
    """{place: value} of a whole record. An empty list or dict is a value too, so that nothing is left out without a word."""
    if isinstance(x, dict) and x:
        return {k: v for a, b in x.items() for k, v in leaves(b, f"{at}.{a}" if at else a).items()}
    if isinstance(x, list) and x:
        return {k: v for n, b in enumerate(x) for k, v in leaves(b, f"{at}.{n}").items()}
    return {at: x}


def stored(controller, name, wanted):
    """{(index, condition): run} of one side of a stored list, read line by line: these files are large."""
    from simq import store
    out = {}
    with open(store.HOME / "results" / f"{STORED[controller][name]}.jsonl") as f:
        for line in f:
            x = json.loads(line)
            p = x["params"]
            if x["status"] == "done" and p["set"] == name and p["index"] in wanted and p["controller"] == controller and p.get("planner") == candidate6.PLANNER[controller] and p.get("options") == candidate.OPTIONS:
                out.update({(p["index"], r["condition"]["name"]): r for r in x["record"]["runs"]})
    return out


def check(batch):
    from simq import store
    new = {(x["params"]["controller"], x["params"]["set"], x["params"]["index"], r["condition"]["name"]): r for x in store.results(batch) if x["status"] == "done" for r in x["record"]["runs"]}
    want = drawn()
    old = {(c, name, *k): r for c in STORED for name in SETS for k, r in stored(c, name, {i for a, b, i in want if (a, b) == (c, name)}).items()}
    good = 0
    for key in ((*w, n) for w in want for n in candidate.CONDITIONS):
        if key not in new or key not in old:
            print(*key, "MISSING", "in the new list" if key not in new else "in the stored one")
            continue
        a, b = (leaves({k: v for k, v in z[key].items()}) for z in (old, new))
        odd = sorted(k for k in a.keys() | b.keys() if k not in CLOCK | NUMBER and (k not in a or k not in b or a[k] != b[k]))
        good += not odd
        if odd:
            print(*key, f"{len(odd)} fields differ:", "; ".join(f"{k} {a.get(k, 'none')!r} -> {b.get(k, 'none')!r}"[:200] for k in odd[:6]))
    total = len(want) * len(candidate.CONDITIONS)
    print(f"{good} of {total} runs equal in every field. Not compared: {', '.join(sorted(CLOCK | NUMBER))}")
    return int(good < total)


if __name__ == "__main__":
    if sys.argv[1] == "jobs":
        for d in drawn():
            print(json.dumps(job(*d)))
    else:
        sys.exit(check(sys.argv[2]))
