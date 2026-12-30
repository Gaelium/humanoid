"""Round 7, step 0: does the merge of the four studies change anything while every new switch is off? Whole records against the stored rows of the lists of round 6. Simulated.

    python -m plant.same7 jobs            30 jobs, entry score.run:one
    python -m plant.same7 check BATCH ...     every run against the stored one, in every field but the clock of the computer. Exit 1 if one differs or is missing
    python -m plant.same7 jobs short, check short BATCH ...     every third of the 30, for a proof after a later merge: 7 with the camera and 3 with the exact room
    python -m plant.same7 steps ENTRY     the other way round: does each step still do what its study ran? One stored job of each, asked for again. ENTRY: one of the three of STUDIED
    python -m plant.same7 steps check BATCH ...     these against the stored ones

THE RULE, written down on 29 December 2026 before any of these jobs ran. Camera: of each of the 15 tasks the request of the four open sets with the smallest sha256("round7|same|SET|INDEX"), then
of all others the 5 smallest. Candidate of round 6. Exact room: of all 600 requests the 10 with the smallest sha256("round7|same known|SET|INDEX"). Candidate of round 4. Conditions none, mid,
firstbuild, firstbuild-high, where the stored list had them all. Nothing about a plan or a result goes into it.

THE RULE for the steps, written down the same day before any of those jobs ran: of the newest list of a study that has the step (STUDIED) the job with the smallest sha256("round7|steps|STEP|SET|INDEX"), of the
scrubbers alone for loft and of those that the step plans for both. A difference is allowed where the merge meant one: the sentences of ASSUMES, and notes.last, the name of the last planner. Anything else
is explained or it is a fault of the merge.
"""
import hashlib
import json
import sys

from robot.home_layout import FULL

from score.regress import CLOCK as CLOCKS

from . import candidate, candidate6

SETS = "dev150", "once01", "once02", "once03"
STORED = dict(camera=dict(dev150="p3j-r6", once01="p3j-r6", once02="once02-r6", once03="once03-r6"), known=dict(dev150="p3h-r4", once01="once01-r4", once02="once02-r6", once03="once03-r6"))
RAN = {("known", "once02"): ["mid", "firstbuild"], ("known", "once03"): ["mid", "firstbuild"]}      # the claim ran the exact room under two conditions only. metrics.order counts the conditions of a job
CLOCK = {*CLOCKS}                   # wall time of this computer, the scorer's own list
ADDED = "metrics.press.scale", "metrics.frames"      # fields that every record has since 30 December 2026: left aside where the older one has nothing there, compared where both have it
SHORT = 3
NUMBER = {"request.claim"}          # the number of the claim for which once02 and once03 were opened. They are open now, and a job names none


MEANT = "metrics.seen.assumes", "metrics.notes.last", "metrics.dry.think_s"          # the last one is a new field of the record
STUDIED = dict(press=("p3k-press-after2", "study12.trace:one", None), dry=("s10-first", "score.run:one", ("planner", "dry")), carton=("p3k-hits-share", "study_hits.trace:one", None),
               beside=("p3k-hits-beside", "study_hits.trace:one", None), far=("s10-first", "score.run:one", ("options", "feel", "far")), deeper=("s10-way", "score.run:one", ("planner", "deeper")), loft=("p3k-hits-loft3", "study_hits.trace:one", None), shelf=("s10-last5", "score.run:one", None), both=("s10-last4", "score.run:one", None),
               spoon=("s10-last6", "score.run:one", None),
               over=("p3l-step7o", "score.run:one", None))      # the job that the rule took from s10-way (d915c46), once more at 9b9c919, which changed the room of the rising hand: against the older one the merge differed


def studied(step):
    """The stored line of the queue that a step is held against."""
    from simq import store
    name, _, path = STUDIED[step]
    lines = [x for x in store.results(name) if x["status"] == "done" and (path is None or has(x["params"], path)) and (step != "both" or x["params"]["index"] % len(FULL) in (2, 3))]
    return min(lines, key=lambda x: hashlib.sha256(f"round7|steps|{step}|{x['params']['set']}|{x['params']['index']}".encode()).hexdigest())


def has(p, path):
    for k in path:
        p = p.get(k) if isinstance(p, dict) else None
    return bool(p)


def checksteps(*batches):
    from simq import store
    new = {json.dumps(x["params"], sort_keys=True): x for name in batches for x in store.results(name)}
    good = 0
    for step in STUDIED:
        old = studied(step)
        p, x = old["params"], new.get(json.dumps(old["params"], sort_keys=True))
        if x is None or x["status"] != "done":
            print(step, p["set"], p["index"], "MISSING")
            continue
        odd = {}
        for a, b in zip(old["record"]["runs"], x["record"]["runs"]):
            a, b = leaves(a), leaves(b)
            for k in differing(a, b, MEANT):
                odd.setdefault(k, []).append((a.get(k, "none"), b.get(k, "none")))
        good += not odd
        touch = [sum(r["delivered_with_touch"] for r in z["record"]["runs"]) for z in (old, x)]
        print(step, STUDIED[step][0], old["commit"][:7], p["set"], p["index"], f"with touch {touch[0]} -> {touch[1]} of {len(x['record']['runs'])},", "equal" if not odd else f"{len(odd)} fields differ: " + "; ".join(f"{k} {v[0]}"[:160] for k, v in sorted(odd.items())[:8]))
    print(f"{good} of {len(STUDIED)} steps equal in every field. {uncompared(MEANT)}")
    return int(good < len(STUDIED))


def drawn():
    """-> [(controller, set, index)]"""
    order = lambda word: sorted(((name, i) for name in SETS for i in range(150)), key=lambda k: hashlib.sha256(f"round7|{word}|{k[0]}|{k[1]}".encode()).hexdigest())
    pool = order("same")
    first = [next(k for k in pool if k[1] % len(FULL) == j) for j in range(len(FULL))]
    return [("camera", *k) for k in first + [k for k in pool if k not in first][:5]] + [("known", *k) for k in order("same known")[:10]]


def job(controller, name, index):
    return dict(set=name, index=index, controller=controller, conditions=RAN.get((controller, name), candidate.CONDITIONS), contacts="all", options=candidate.OPTIONS, planner=candidate6.PLANNER[controller])


def differing(a, b, aside=()):
    """The fields in which two records differ, both as ``leaves``, the older one first. Without the clock, the number of the claim, whatever begins with one of ``aside``, and what records have only since then."""
    new = tuple(f"{x}." for x in ADDED if not any(k.startswith(f"{x}.") for k in a))           # with the dot: metrics.frames_lost is another field
    return sorted(k for k in a.keys() | b.keys() if k not in CLOCK | NUMBER and not k.startswith((*aside, *new)) and (k not in a or k not in b or a[k] != b[k]))


def uncompared(aside=()):
    """What ``differing`` leaves out, in words."""
    names = sorted({".".join(x for x in k.split(".") if not x.isdigit()) for k in CLOCK | NUMBER})
    return f"Not compared: {', '.join([*names, *aside])}; and {', '.join(ADDED)} where the older record has none"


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


def check(*batches, every=1):
    from simq import store
    want = drawn()[::every]
    new = {(x["params"]["controller"], x["params"]["set"], x["params"]["index"], r["condition"]["name"]): r for batch in batches for x in store.results(batch)
           if x["status"] == "done" and x["params"] == json.loads(json.dumps(job(*(x["params"][k] for k in ("controller", "set", "index"))))) for r in x["record"]["runs"]}
    old = {(c, name, *k): r for c in STORED for name in SETS for k, r in stored(c, name, {i for a, b, i in want if (a, b) == (c, name)}).items()}
    good = 0
    keys = [(*w, n) for w in want for n in job(*w)["conditions"]]
    for key in keys:
        if key not in new or key not in old:
            print(*key, "MISSING", "in the new list" if key not in new else "in the stored one")
            continue
        a, b = (leaves({k: v for k, v in z[key].items()}) for z in (old, new))
        odd = differing(a, b)
        good += not odd
        if odd:
            print(*key, f"{len(odd)} fields differ:", "; ".join(f"{k} {a.get(k, 'none')!r} -> {b.get(k, 'none')!r}"[:200] for k in odd[:6]))
    total = len(keys)
    print(f"{good} of {total} runs equal in every field. {uncompared()}")
    return int(good < total)


if __name__ == "__main__":
    if sys.argv[1] == "jobs":
        for d in drawn()[::SHORT if sys.argv[2:] == ["short"] else 1]:
            print(json.dumps(job(*d)))
    elif sys.argv[1:3] == ["steps", "check"]:
        sys.exit(checksteps(*sys.argv[3:]))
    elif sys.argv[1] == "steps":
        for step, (_, entry, _) in STUDIED.items():
            if entry == sys.argv[2]:
                print(json.dumps(studied(step)["params"]))
    else:
        short = sys.argv[2:3] == ["short"]
        sys.exit(check(*sys.argv[2 + short:], every=SHORT if short else 1))
