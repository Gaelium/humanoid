"""Round 8, step 0: what the foundation of round 8 must not change, and what it moved without changing. Whole records against stored rows of the queue, field by field (plant/same7.py compares). Simulated.

    python -m plant.same8 jobs off            20 jobs, entry score.run:one: the candidate of round 6 with every new switch off
    python -m plant.same8 jobs seven          10 jobs, the same for candidate 7
    python -m plant.same8 jobs moved          12 jobs of the studies with sight or nearer once more, now that plant/frames.py takes their frames
    python -m plant.same8 jobs shelves        10 jobs: five shelves with candidate 7 and with everything that round 8 may add
    python -m plant.same8 jobs turned         3 jobs of candidate 7, each condition with the moved and with the turned camera
    python -m plant.same8 jobs looks          46 jobs with sight, to see how long a look takes in the queue and what its new clock costs
    python -m plant.same8 jobs variants       16 jobs: eight of these requests with a hand that hardly shows, and with a hand that is 2 mm off the model
    python -m plant.same8 jobs joined         9 jobs, now that score/looks.py compares every further frame and neither sight nor nearer is a study
    python -m plant.same8 jobs off 10         the first 10 of off alone, for a proof after a later merge: the four hand-overs and one of each of six other tasks. Checked with check off BATCH 10
    python -m plant.same8 check off|seven|moved|shelves|turned|looks|variants|joined BATCH     every run against the stored one, in every field but the clock of the computer. Exit 1 if one differs or is missing

THE RULE, written down on 30 December 2026 before any of these jobs ran. No plan and no result goes into it.
off     sets dev150, once01, once02, once03, order sha256("round8|same|SET|INDEX"). The first four hand-overs, the first of each of the 14 other tasks, then the first two of all that are left: 20. At least four hand-overs,
        because on 29 December a merge changed every hand-over while all switches were off, and the one hand-over of the older rule was what showed it. Conditions none, mid, firstbuild, firstbuild-high, camera, options and
        planner of round 6, against p3j-r6, once02-r6 and once03-r6.
seven   sets dev150 and once01, the first two that the list p3l-r7 runs, order sha256("round8|same seven|SET|INDEX"). The first two shelves, the first four hand-overs, then the first of each of the first four other tasks
        that come up: 10. The same conditions, options and planner of candidate 7, against the rows of p3l-r7 with just these names. No other row of that list is looked at before it is finished.
        Added after the reading: the sentence about loft in metrics.seen.assumes was put in other words by 662a31b5, after p3l-r7 had begun. Such sentences are compared apart and printed.
moved   the nine jobs with sight that the judge of round 8 had already asked for again (judge8.lists, sight: seven with a moved camera, two with a turned one) and his three jobs with nearer, against the stored rows of study 17. Four
        hand-overs are not among them: no list with everything off. To be run from the commit that moves the frames and changes nothing else, because the next one charges a look 2 s. What the move renames is left aside (MOVED).
        Written before the lists below ran, the same day:
shelves the four shelves that candidate 7 delivers as a first build and that sight lost (dev150 39 and 69, once02 99, once03 99, judge of round 8), and once01 84, which has no plan. Candidate 7 against EIGHT, one commit. Every
        field equal but the options themselves, the word study and the list of assumptions, or shelves are not left alone. In r8-shelves (9eef95d9) every run moved the same, but the record noted {} for the switch pace, which was
        on and found no bin. Since then pace says "tasks" like the others, and the list runs once more as r8-shelves2.
turned  sets dev150 and once01, order sha256("round8|turned|SET|INDEX"), the first three of three tasks. Candidate 7 at mid, mid-turned, firstbuild, firstbuild-turned: equal in pairs but for the name of the condition, and the order
        of the runs. Then the arm without sight has to be run once only for both cameras.
looks   the 46 requests of the judge's list kept (j8c-keep) that are no shelves, delivered by candidate 7 in all four conditions, with sight as it is now: charged 2 s, with capped work. DECIDES whether a look of the queue is done within its 2 s, and
        whether the cap or the clock loses anything. EXPECTED: none of some 370 looks over 2 s, and give or take 2 of 184 runs against j8c-keep.
variants    order sha256("round8|variants|SET|INDEX") over the requests of looks, the first of each of the first eight tasks: "gloss": .7 (the camera loses 70% of the points on the hands) and "sight": {"bulk": .002} (the hand is 2 mm
        thicker in the controller's model than it is), at none, firstbuild and firstbuild-turned. Shows that both work as plain settings of a job and what they do to the looks. No bar, and too few to tell what they cost.
        The three jobs of moved with nearer differ since the arms ride with the base in that frame (plant/frames.py, 30 December): their rows are those of r8-nearer-rides.
        Written on 30 December, after the check of the further frames was merged and before the list ran:
joined  without the word study: the three requests with nearer, four conditions, against r8-nearer-rides, and of the requests of looks the first of each of the first four tasks by sha256("round8|joined|SET|INDEX"), four conditions, against
        r8-looks2. Every field equal but the word study: then the runs of the trial are those that the check and the separate reader have seen. Two of these four again with both turned cameras beside it, which no stored list has:
        they have to pass the check, and nothing is held against them.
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
EIGHT = dict(options=dict(candidate7.OPTIONS, sight=dict(skip=["shelf"]), centre=dict(share=.03, rest=.01), gentle=dict(more=dict(bin=dict(stand=8, fade=.6, follow=.001, firm=.3, edge=.3, middle=.01)))),
             planner=dict(candidate7.PLANNER["camera"], edge=dict(tasks=["shelf"]), force=dict(box=20, near=22), nearer=dict(skip=["shelf"]), both=True, pace=dict(tasks=["bin"], bin=dict(Land=1.2))))
LEFT = "options", "request.study", "metrics.seen.assumes"         # what two arms may differ in where a step does nothing
SHELVES = ("dev150", 39), ("dev150", 69), ("once02", 99), ("once03", 99), ("once01", 84)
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
    print(f"{good} of {total} runs equal in every field, the true errors of the looks included. {same7.uncompared(MOVED[2:])}")
    return int(good < total)


def shelves():
    return [dict(set=name, index=index, controller="camera", conditions=candidate.CONDITIONS, contacts="all", **arm, **more) for name, index in SHELVES for arm, more in ((ARM["seven"], {}), (EIGHT, dict(study=True)))]


def turned():
    keys, seen = sorted(((name, i) for name in ("dev150", "once01") for i in range(150)), key=lambda k: hashlib.sha256(f"round8|turned|{k[0]}|{k[1]}".encode()).hexdigest()), {}
    for k in keys:
        seen.setdefault(task(k), k)
    return [dict(job("seven", *k), conditions=["mid", "mid-turned", "firstbuild", "firstbuild-turned"]) for k in list(seen.values())[:3]]


def looks():
    """By the names in that finished list. judge8.lists.kept draws them from the results of other lists, p3l-r7 among them, and would draw others today."""
    from simq import store
    jobs = {json.dumps(x["params"], sort_keys=True): x["params"] for x in store.results("j8c-keep")}
    return [jobs[k] for k in sorted(jobs) if task((jobs[k]["set"], jobs[k]["index"])) != "shelf"]


VARIANTS = dict(gloss=dict(gloss=.7), bulk=dict(options=dict(sight=dict(bulk=.002))))


def variants():
    seen = {}
    for p in sorted(looks(), key=lambda p: hashlib.sha256(f"round8|variants|{p['set']}|{p['index']}".encode()).hexdigest()):
        seen.setdefault(task((p["set"], p["index"])), p)
    return [dict(p, conditions=["none", "firstbuild", "firstbuild-turned"], **dict(more, options=dict(p["options"], **more.get("options", {})))) for p in list(seen.values())[:8] for more in VARIANTS.values()]


def errors(r):
    """[(used, mm that the look is off the true error)] of every look of a run. The true errors stand in the record alone, the controller never has them."""
    out, true, place, was = [], r["metrics"].get("sight") or [], -1, None
    for k in ((r["metrics"].get("controller") or {}).get("sight") or {}).get("looks") or ():
        place, was = place + (k["at"] != was), k["at"]
        if place < len(true):
            out.append((k["used"], sum((x - y) ** 2 for x, y in zip(k["off_mm"], true[place]["true_mm"][k["hand"]])) ** .5))
    return out


def checkvariants(batch):
    want, plain = variants(), runs("r8-looks2", looks())
    for name, some in (("gloss", want[::2]), ("bulk", want[1::2])):
        new = runs(batch, some)
        for c in some[0]["conditions"]:
            keys = [k for k in new if k[2] == c]
            for what, them in ((name, new), ("neither", plain)):
                e = [x for k in keys if k in them for x in errors(them[k])]
                used = sorted(mm for ok, mm in e if ok)
                if used:
                    print(f"{c}, {what}: with touch {sum(them[k]['delivered_with_touch'] for k in keys if k in them)} of {sum(k in them for k in keys)}, {len(used)} of {len(e)} looks used, off by {used[len(used) // 2]:.1f} mm in the middle, {used[-1]:.1f} at most")
    return int(sum(len(runs(batch, [p])) for p in want) < 3 * len(want))


def checkpairs(what, batch):
    good = total = 0
    if what == "shelves":
        want = shelves()
        pairs = [(runs(batch, [a]), runs(batch, [b]), (a["set"], a["index"], c), (a["set"], a["index"], c), LEFT) for a, b in zip(want[::2], want[1::2]) for c in a["conditions"]]
    else:
        pairs = [(x := runs(batch, [p]), x, (p["set"], p["index"], n), (p["set"], p["index"], f"{n}-turned"), ("condition.name", "condition.turned", "metrics.order")) for p in turned() for n in ("mid", "firstbuild")]
    for one, two, k, l, aside in pairs:
        odd = differ(one[k], two[l], aside) if k in one and l in two else [("the run", k in one, l in two)]
        good, total = good + (not odd), total + 1
        print(task(k), *k[:2], l[2], "delivered with touch" if k in one and one[k]["delivered_with_touch"] else "not delivered", "equal" if not odd else f"{len(odd)} fields differ: " + "; ".join(f"{f} {x!r} -> {y!r}"[:200] for f, x, y in odd[:6]))
    print(f"{good} of {total} pairs of runs equal in every field. {same7.uncompared(pairs[0][4])}")
    return int(good < total)


def checklooks(batch):
    want = looks()
    new, old = runs(batch, want), runs("j8c-keep", want)
    times = sorted((r["metrics"]["step_max_ms"], *k) for k, r in new.items() if r["executed"])
    n = sum(len(r["metrics"].get("sight") or ()) for r in new.values())
    print(f"{len(new)} of {4 * len(want)} runs, {n} looks. The longest step of a run, wall time, a look or not: in the middle {times[len(times) // 2][0]:.0f} ms, nine in ten below {times[int(.9 * len(times))][0]:.0f}, longest {times[-1][0]:.0f}; "
          f"over 2 s: {[z for z in times if z[0] > 2000.] or 'none'}")
    for c in candidate.CONDITIONS:
        keys = [k for k in new if k[2] == c and k in old]
        print(f"{c}: with touch {sum(old[k]['delivered_with_touch'] for k in keys)} -> {sum(new[k]['delivered_with_touch'] for k in keys)} of {len(keys)}; won {[k[:2] for k in keys if new[k]['delivered_with_touch'] and not old[k]['delivered_with_touch']]}, "
              f"lost {[(*k[:2], new[k]['cause']) for k in keys if old[k]['delivered_with_touch'] and not new[k]['delivered_with_touch']]}")
    return int(len(new) < 4 * len(want))


def joined():
    plain = lambda p, **more: dict({k: v for k, v in p.items() if k != "study"}, **more)
    near, seen = [z for name, _, z in moved() if name == "p3o-s17-nearer"], {}
    for p in sorted(looks(), key=lambda p: hashlib.sha256(f"round8|joined|{p['set']}|{p['index']}".encode()).hexdigest()):
        seen.setdefault(task((p["set"], p["index"])), p)
    sees = list(seen.values())[:4]
    return [plain(p) for p in near + sees] + [plain(p, conditions=["mid-turned", "firstbuild-turned"]) for p in sees[:2]]


def checkjoined(batch):
    good = total = 0
    for p in joined():
        new = runs(batch, [p])
        old = {**runs("r8-nearer-rides", [dict(p, study=True)]), **runs("r8-looks2", [dict(p, study=True)])}
        for c in p["conditions"]:
            key = p["set"], p["index"], c
            a, b, turned = old.get(key), new.get(key), c.endswith("-turned")
            odd = [("the run", bool(a), bool(b))] if not b or not a and not turned else differ(a, b, ("request.study",)) if a else []
            good, total = good + (not odd), total + 1
            print(task(key), *key, "delivered with touch" if b and b["delivered_with_touch"] else b and b["cause"], b and b["metrics"].get("frames"), "passed the check, nothing to hold it against" if turned and b else "equal" if not odd else f"{len(odd)} fields differ: " + "; ".join(f"{k} {x!r} -> {y!r}"[:200] for k, x, y in odd[:6]))
    print(f"{good} of {total} runs as they have to be. {same7.uncompared(('request.study',))}")
    return int(good < total)


LISTS = dict(moved=lambda: [z for _, _, z in moved()], shelves=shelves, turned=turned, looks=looks, variants=variants, joined=joined)


def runs(batch, want):
    """{(set, index, condition): run} of these jobs alone. The file is read line by line, and a line with another name or other options is dropped before anything of its record is looked at."""
    from simq import store
    plain = lambda p: json.dumps({k: v for k, v in p.items() if k != "claim"}, sort_keys=True)      # once02-r6 and once03-r6 name the claim for which the sets were opened; a job names none any more
    text, out = {plain(json.loads(json.dumps(p))) for p in want}, {}
    with open(store.HOME / "results" / f"{batch}.jsonl") as f:
        for line in f:
            x = json.loads(line)
            if x["status"] == "done" and plain(x["params"]) in text:
                out.update({(x["params"]["set"], x["params"]["index"], r["condition"]["name"]): r for r in x["record"]["runs"]})
    return out


def differ(a, b, aside=()):
    """[(field, before, now)] of two records, without the clock and the number of the claim."""
    a, b = same7.leaves(a), same7.leaves(b)
    return [(k, a.get(k, "none"), b.get(k, "none")) for k in same7.differing(a, b, aside)]


def check(what, batch, first=None):
    want = [job(what, *k) for k in drawn(what)[:first and int(first)]]
    new, old, good, whole, reworded = runs(batch, want), {}, 0, 0, {}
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
            for text in [(x, y) for k, x, y in odd if k.startswith("metrics.seen.assumes.")] if what == "seven" else ():
                reworded.setdefault(text, []).append(key)
            odd = [x for x in odd if what != "seven" or not x[0].startswith("metrics.seen.assumes.")]
            equal += not odd
            if odd:
                print(*key, f"{len(odd)} fields differ:", "; ".join(f"{k} {x!r} -> {y!r}"[:200] for k, x, y in odd[:6]))
        good, whole = good + equal, whole + (equal == len(p["conditions"]))
        print(f"{task((p['set'], p['index']))} {p['set']} {p['index']}: {equal} of {len(p['conditions'])} runs equal, {sum(new.get((p['set'], p['index'], c), {}).get('delivered_with_touch', False) for c in p['conditions'])} delivered with touch")
    total = sum(len(p["conditions"]) for p in want)
    for (x, y), keys in reworded.items():
        print(f"In {len(keys)} of these runs a sentence that the record carries along reads otherwise: {x!r} -> {y!r}")
    print(f"{good} of {total} runs on {whole} of {len(want)} requests equal in every field. {same7.uncompared()}")
    return int(good < total)


if __name__ == "__main__":
    if sys.argv[1:2] == ["jobs"]:
        for p in LISTS[sys.argv[2]]() if sys.argv[2] in LISTS else [job(sys.argv[2], *k) for k in drawn(sys.argv[2])[:int(sys.argv[3]) if sys.argv[3:] else None]]:
            print(json.dumps(p))
    elif sys.argv[1:2] == ["check"]:
        what, batch, *first = sys.argv[2:]
        sys.exit(checkmoved(batch) if what == "moved" else checklooks(batch) if what == "looks" else checkvariants(batch) if what == "variants" else checkjoined(batch) if what == "joined" else checkpairs(what, batch) if what in LISTS else check(what, batch, *first))
    else:
        print(__doc__)
