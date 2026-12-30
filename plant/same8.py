"""Round 8, step 0: what the foundation of round 8 must not change, and what it moved without changing. Whole records against stored rows of the queue, field by field (plant/same7.py compares). Simulated.

    python -m plant.same8 jobs off            20 jobs, entry score.run:one: the candidate of round 6 with every new switch off
    python -m plant.same8 jobs seven          10 jobs, the same for candidate 7
    python -m plant.same8 jobs moved          12 jobs of the studies with sight or nearer once more, now that plant/frames.py takes their frames
    python -m plant.same8 check off|seven|moved BATCH     every run against the stored one, in every field but the clock of the computer. Exit 1 if one differs or is missing

THE RULE, written down on 30 December 2026 before any of these jobs ran. No plan and no result goes into it.
off     sets dev150, once01, once02, once03, order sha256("round8|same|SET|INDEX"). The first four hand-overs, the first of each of the 14 other tasks, then the first two of all that are left: 20. At least four hand-overs,
        because on 29 December a merge changed every hand-over while all switches were off, and the one hand-over of the older rule was what showed it. Conditions none, mid, firstbuild, firstbuild-high, camera, options and
        planner of round 6, against p3j-r6, once02-r6 and once03-r6.
seven   sets dev150 and once01, the first two that the list p3l-r7 runs, order sha256("round8|same seven|SET|INDEX"). The first two shelves, the first four hand-overs, then the first of each of the first four other tasks
        that come up: 10. The same conditions, options and planner of candidate 7, against the rows of p3l-r7 with just these names. No other row of that list is looked at before it is finished.
moved   the nine jobs with sight that the judge of round 8 had already asked for again (judge8.lists, sight: seven with a moved camera, two with a turned one) and his three jobs with nearer, against the stored rows of study 17. Four
        hand-overs are not among them: no list with everything off. To be run from the commit that moves the frames and changes nothing else, because the next one charges a look 2 s. What the move renames is left aside (MOVED).
"""
import hashlib
import json
import sys

from robot.home_layout import FULL

from . import candidate, candidate6, candidate7, same7

SETS = dict(off=("dev150", "once01", "once02", "once03"), seven=("dev150", "once01"))
WORD = dict(off="same", seven="same seven")
ARM = dict(off=dict(options=candidate.OPTIONS, planner=candidate6.PLANNER["camera"]), seven=dict(options=candidate7.OPTIONS, planner=candidate7.PLANNER["camera"]))
MOVED = "sight", "metrics.sight", "condition.name", "condition.turned", "metrics.seen.assumes"          # where the true errors of each look stand, and the name of a turned camera
STORED = dict(off=same7.STORED["camera"], seven=dict(dev150="p3l-r7", once01="p3l-r7"))


def task(key):
    return FULL[key[1] % len(FULL)]


def order(what):
    return sorted(((name, i) for name in SETS[what] for i in range(150)), key=lambda k: hashlib.sha256(f"round8|{WORD[what]}|{k[0]}|{k[1]}".encode()).hexdigest())


def drawn(what):
    """-> [(set, index)]"""
    every = order(what)
    of = lambda t: [k for k in every if task(k) == t]
    if what == "off":
        out = of("handoff")[:4] + [of(t)[0] for t in FULL if t != "handoff"]
        return out + [k for k in every if k not in out][:2]
    others = dict.fromkeys(t for t in map(task, every) if t not in ("shelf", "handoff"))
    return of("shelf")[:2] + of("handoff")[:4] + [of(t)[0] for t in list(others)[:4]]


def job(what, name, index):
    return dict(set=name, index=index, controller="camera", conditions=candidate.CONDITIONS, contacts="all", **ARM[what])


def moved():
    """[(batch, stored job, the same in the words of today)]"""
    from judge8 import lists
    from study17 import sight
    return [(x[0], p, dict(sight.renewed(p), study=True)) for name, first in (("sight", "p3o-s17"), ("plan", "p3o-s17")) for x in lists.AGAIN[name] if x[0].startswith(first) for p in lists.stored(*x)]


def checkmoved(batch):
    good = total = 0
    for name, before, now in moved():
        old, new = runs(name, [before]), runs(batch, [now])
        for c, d in zip(before["conditions"], now["conditions"]):
            a, b = old.get((before["set"], before["index"], c)), new.get((now["set"], now["index"], d))
            odd = differ(a, b, MOVED) if a and b else [("the run", bool(a), bool(b))]
            looks = [a.get("sight") == b["metrics"].get("sight")] if a and b else []
            good, total = good + (not odd and all(looks)), total + 1
            if odd or not all(looks):
                print(name, before["set"], before["index"], d, f"{len(odd)} fields differ, true errors of the looks equal: {looks}:", "; ".join(f"{k} {x!r} -> {y!r}"[:200] for k, x, y in odd[:6]))
    print(f"{good} of {total} runs equal in every field, the true errors of the looks included. Not compared: {', '.join(sorted(same7.CLOCK | same7.NUMBER))}, {', '.join(MOVED[2:])}")
    return int(good < total)


def runs(batch, want):
    """{(set, index, condition): run} of these jobs alone. The file is read line by line, and a line with another name or other options is dropped before anything of its record is looked at."""
    from simq import store
    text, out = {json.dumps(json.loads(json.dumps(p)), sort_keys=True) for p in want}, {}
    with open(store.HOME / "results" / f"{batch}.jsonl") as f:
        for line in f:
            x = json.loads(line)
            if x["status"] == "done" and json.dumps(x["params"], sort_keys=True) in text:
                out.update({(x["params"]["set"], x["params"]["index"], r["condition"]["name"]): r for r in x["record"]["runs"]})
    return out


def differ(a, b, aside=()):
    """[(field, before, now)] of two records, without the clock and the number of the claim."""
    a, b = same7.leaves(a), same7.leaves(b)
    return [(k, a.get(k, "none"), b.get(k, "none")) for k in sorted(a.keys() | b.keys()) if k not in same7.CLOCK | same7.NUMBER and not k.startswith(tuple(aside)) and (k not in a or k not in b or a[k] != b[k])]


def check(what, batch):
    want = [job(what, *k) for k in drawn(what)]
    new, old, good, whole = runs(batch, want), {}, 0, 0
    for name in dict.fromkeys(STORED[what].values()):
        old.update(runs(name, [p for p in want if STORED[what][p["set"]] == name]))
    for p in want:
        equal = 0
        for c in p["conditions"]:
            key = p["set"], p["index"], c
            if key not in new or key not in old:
                print(*key, "MISSING", "in the new list" if key not in new else "in the stored one")
                continue
            odd = differ(old[key], new[key])
            equal += not odd
            if odd:
                print(*key, f"{len(odd)} fields differ:", "; ".join(f"{k} {x!r} -> {y!r}"[:200] for k, x, y in odd[:6]))
        good, whole = good + equal, whole + (equal == len(p["conditions"]))
        print(f"{task((p['set'], p['index']))} {p['set']} {p['index']}: {equal} of {len(p['conditions'])} runs equal, {sum(new.get((p['set'], p['index'], c), {}).get('delivered_with_touch', False) for c in p['conditions'])} delivered with touch")
    total = sum(len(p["conditions"]) for p in want)
    print(f"{good} of {total} runs on {whole} of {len(want)} requests equal in every field. Not compared: {', '.join(sorted(same7.CLOCK | same7.NUMBER))}")
    return int(good < total)


if __name__ == "__main__":
    if sys.argv[1:2] == ["jobs"]:
        for p in [z for _, _, z in moved()] if sys.argv[2] == "moved" else [job(sys.argv[2], *k) for k in drawn(sys.argv[2])]:
            print(json.dumps(p))
    elif sys.argv[1:2] == ["check"]:
        sys.exit(checkmoved(sys.argv[3]) if sys.argv[2] == "moved" else check(*sys.argv[2:]))
    else:
        print(__doc__)
