"""The fourth candidate of package 3: candidate 7 (plant/candidate7.py, not changed here) with the two steps of round 8 that stayed, sight and bins. For the camera only. Its lists and how each of them is
read. Everything simulated. The claim that could follow stands in plant/claimed8.py.

    python -m plant.candidate8 steps              every step that stayed, with the sentence on its trial (STEPS below), and what went out
    python -m plant.candidate8 say                what stands beside every number of this candidate
    python -m plant.candidate8 draw               writes plant/jobs/r8/candidate8.json: the 30 requests of the joint trial. COMMIT IT before the next line
    python -m plant.candidate8 joint              round 6 and this candidate on them, six conditions, 60 jobs. Entry score.run:one
    python -m plant.candidate8 drawn              this candidate on the robot as drawn, dev150 0 to 59 under none, firstbuild and firstbuild-turned, 60 jobs. Entry bodies.trial:one
    python -m plant.candidate8 full               the gate: this candidate on dev150, once01, once02 and once03, four conditions, 600 jobs. Entry score.run:one
    python -m plant.candidate8 turned             the same requests with the turned camera, firstbuild and mid, 600 jobs. Entry score.run:one
    python -m plant.candidate8 read joint BATCH [write]
    python -m plant.candidate8 read drawn BATCH [write]                       against the stored runs p3l-drawn-r6 and p3l-drawn-r7 of the same robot
    python -m plant.candidate8 read gate BATCH TURNED [p3l-r7] [write]        both lists together, against the stored runs of round 6; with p3l-r7 also against candidate 7. write: plant/jobs/r8/candidate8.json
Every list goes in with --timeout 7200.

WHAT IS IN IT. sight takes the place of edge on every task but shelves, which keep edge and get no second look. bins acts on bins alone. Out of round 8: near and nearer missed their bars (OUT below). both is NOT SHOWN and
not in here: it finds a plan for 0 of the 3 fresh requests that were left, nothing ran, and the lead has not decided. If it is to come in (python -m plant.trial8 keep both yes WHY), PLANNER gets both=True, and
tests/test_candidate8.py fails until it does.

WHAT SIGHT TAKES FOR GRANTED: the camera and the hands are as rigid as in the simulator, the lens and the depths as calibrated but for noise, the hands have the shape of their model, and nothing on them is black or glossy.
An error of the base it can't see, because camera and hands ride on it. The injected error of the room is a camera that stands elsewhere, and a look at the own hands cancels that exactly; on a real mount a turn of half
a degree does as much, and that it cancels in part. So beside each count of this candidate stands the count with the turned camera. Tried on 24 used requests as a first build (plant/jobs/r8/strange.json, no rates):
candidate 7 delivers 15, sight 24, with 70% of the points on the hands lost 24, with a model 2 mm larger than the hand 22; turned camera 15, 18, 19 and 19.
WHAT NEARER WOULD HAVE TAKEN FOR GRANTED: the floor up to 0.30 m farther in is free, and the base comes back to where it began; the drive was not simulated. It is out, so no number of this candidate rests on that. What reread
takes for granted (a shelf board level behind its front edge, nothing hanging lower) is in here since candidate 7, and the counts are also given without the requests on which it acted.

THE RULE OF THE JOINT TRIAL, written down on 31 December 2026 before the draw. All of its requests are USED: fresh7 has no fresh one to spare, so this shows whether the steps disturb each other and is no rate for unseen
rooms. The pool: every request of fresh7 that a step of round 7 or 8 or the joint trial of candidate 7 has run (plant/unused.py), without those of nearer, which have no plan with either side. The order within a task:
first those on which dry, carton, loft, deeper or bins acted in their own trial, because sight has never run together with the first four, then by sha256("round8|joint|fresh7|INDEX"). Each of the 15 tasks gives its first
in a familiar and its first in an unfamiliar room; where one kind lacks, the second of the other.
WHAT IT IS READ FOR. (1) Every run that round 6 delivers and this candidate doesn't, by name with its cause. (2) Where the very same arm has run before (sight or bins alone on the requests of their trials, near's base arm),
the run has to end in the same state. (3) Against the runs of candidate 7 on the same requests, what round 8 wins and loses there. The steps DISTURB EACH OTHER if two runs or more are lost, of the six conditions,
in which sight acts together with one and the same other step and which the trial of that step alone delivers. Then the lists of the gate wait until the cause is known. No bar, and no step gets another form.
"""
import hashlib
import json
import sys

from . import candidate7, trial7, trial8, unused
from .candidate7 import CONDITIONS, GROUPS, OPEN, SETS, count, hard, numbers, rest, told

NAME = "p3r-r8"
OPTIONS = dict(candidate7.OPTIONS, centre=dict(share=.03, rest=.01), gentle=dict(more=dict(bin=dict(stand=8, fade=.6, follow=.001, firm=.3, edge=.3, middle=.01))), sight=dict(skip=["shelf"]))
PLANNER = dict(camera=dict(candidate7.PLANNER["camera"], edge=dict(tasks=["shelf"]), pace=dict(tasks=["bin"], bin=dict(Land=1.2))))
ARMS = dict(r6=candidate7.ARMS["r6"], r8=dict(options=OPTIONS, planner=PLANNER["camera"]))
NEW = dict(          # on fresh requests, runs under four conditions, delivered with touch, against candidate 7. tests/test_candidate8.py holds every count against plant/jobs/r8
    sight="The robot looks at its own hands with its depth camera just before they go in and again before they close, and moves them by what it sees; in place of edge, on all tasks but shelves. It acts on 56 of the 59 fresh requests "
          "looked at: 11 runs won and 4 lost of 224, above 10 N 21 to 19; with the turned camera 6 won and 2 lost of 112, above 10 N 11 to 11.",
    bins="A bin is held more loosely while it stands on something, gripped more firmly in between, not beside its middle, and set down more slowly. It acts on 20 of the 24 fresh bins looked at: 0 runs won and 0 lost of 80, "
         "above 10 N 16 to 5; with the turned camera 0 won and 0 lost of 40, above 10 N 9 to 5. The third trial against pressing and no new idea.")
STEPS = dict(candidate7.STEPS, **NEW)
OUT = dict(
    near="OUT. Dishes that hang beside the line between the hands are held with 22 N instead of 11. Delivered runs above 10 N rose from 13 to 16 of 80, where they had not to rise; with the turned camera from 7 to 13 of 40.",
    nearer="OUT. A robot without a plan drives up to 0.30 m farther in, looks once more and plans from there; it takes the floor there as free. Of the 55 runs of 64 that it newly delivered 20 press above 10 N, and 11 were allowed; "
           "with the turned camera 8 of the 24 runs of 32.",
    both="NOT SHOWN AND NOT IN HERE. Two hands may stop at more places and take more grips. It finds a plan for 0 of the 3 fresh requests that were left, so nothing ran. The lead decides.")
TURNED = trial8.TURNED                                                  # {condition: the same errors at the article, from a camera that is turned}
BARS, PRESSED, WAS = candidate7.BARS, candidate7.PRESSED, candidate7.WAS      # the orders of the lead of 29 December 2026, 06:30 UTC, unmoved
TURNED_BAR = 513                                                        # firstbuild-turned: the orders of 30 December 2026, 16:00 UTC
FILE = unused.OUT / "candidate8.json"
SAID = ("Simulated, camera, one generator of rooms, body outboard155. The jaws squeeze round articles with 22 N, dishes with 11, bins with 16, cartons with 20 and the end of a spoon's handle with 15, and nothing can break in the "
        "simulation")
AS_DRAWN = candidate7.AS_DRAWN
EXPECTED = dict(
    joint="Written before the draw. 30 used requests, all with a plan but 0 to 3. Where the same arm has run before every run ends in the same state. Of 120 runs with the moved camera 6 to 14 won and 0 to 2 lost against round 6, with the "
          "turned one 2 to 7 won and 0 to 2 lost of 60. No pair of steps to blame for two lost runs.",
    drawn="Written before the list ran. The stored runs give round 6 51 and candidate 7 51 of 60 without errors, and 45 and 46 as a first build. This candidate 50 to 52 and 48 to 52, with the turned camera 46 to 50. Most likely lost: "
          "spoon 19 without errors, which slipped with sight in study 17.",
    gate="Written before either list ran. The brief put together 546 first builds, 552 at mid, 558 without errors and 546 with the hands too high for a candidate with near, nearer and both; those three are out, and by the development "
         "counts they stood for about 11, 13, 10 and 13 of them. So firstbuild 527 to 540: met. mid 534 to 543 around the bar of 538: open. none 546 to 550 around the bar of 548: open. firstbuild-high 522 to 538: met. "
         "Turned camera firstbuild 508 to 526 around the bar of 513: open. Above 10 N 75 to 95 of 1,200 on once02 and once03, where 93 are allowed: likely but not sure; 75 to 95 on dev150 and once01: met.")


def assumes():
    """What this candidate takes for true without having seen it, as sentences. Those that candidate 7 did not need come first."""
    from score import controllers
    new, old = (controllers.assumes(dict(z["options"], planner=z["planner"]), "camera") for z in (ARMS["r8"], candidate7.ARMS["r7"]))
    return [x for x in new if x not in old] + [x for x in old if x in new]


def say(robot=""):
    """robot: what a list ran on, where that is not the simple robot of the other lists."""
    from . import candidate6
    print(f"{SAID}. {OPEN}. {robot}{candidate6.LIMITS}\n{trial8.PLAN['beside']}\n{trial8.PLAN['presses']}")
    for x in assumes():
        print(f"ASSUMED: {x}")


# --- lists --------------------------------------------------------------------------------------------
def draw():
    """[[set, index], ...], two of each task, by THE RULE OF THE JOINT TRIAL."""
    from score import sets
    acts = {tuple(k) for s in ("dry", "carton", "loft", "deeper") for k in trial7.known(s)["run"]} | {tuple(k) for k in trial8.known("bins")["run"]}
    pool, cases, out = {}, sets.read("fresh7")["cases"], []
    for k in unused.run().keys() - {tuple(k) for k in trial8.known("nearer")["run"]}:
        if k[0] == "fresh7":
            c = cases[k[1]]
            pool.setdefault((c["task"], c["cell"] in sets.FAMILIAR), []).append((k not in acts, hashlib.sha256(f"round8|joint|fresh7|{k[1]}".encode()).hexdigest(), k[1]))
    for task in candidate7.same7.FULL:
        near, far = (sorted(pool.get((task, home), [])) for home in (True, False))
        out += (near[:1] + far[:1] + near[1:] + far[1:])[:2]
    return [["fresh7", i] for *_, i in out]


def noted():
    return json.loads(FILE.read_text()) if FILE.exists() else {}


def note(**more):
    trial8.save(FILE.stem, dict(noted(), **more))


def job(side, name, index, conditions=CONDITIONS, **more):
    return dict(set=name, index=index, controller="camera", conditions=list(conditions), contacts="all", **ARMS[side], **more)


def joint():
    return [job(side, *k, (*CONDITIONS, *TURNED.values())) for k in noted()["joint"]["run"] for side in ARMS]


def drawn():
    import bodies
    from bodies import trial
    return [job("r8", "dev150", i, (*trial.CHECKED, TURNED["firstbuild"]), **bodies.DESIGNS["drawn"]) for i in range(60)]


def full():
    return [job("r8", name, i) for name in SETS for i in range(150)]


def turned():
    return [job("r8", name, i, (TURNED["firstbuild"], TURNED["mid"])) for name in SETS for i in range(150)]


# --- one run --------------------------------------------------------------------------------------------
def acted(r):
    """{step: True where it changed what the robot did, False where it only looked or thought longer}, by the record of a run."""
    m, out = r["metrics"], candidate7.acted(r)
    if looks := ((m.get("controller") or {}).get("sight") or {}).get("looks"):
        out["sight"] = any(x.get("used") for x in looks)                    # False: no look was believed, and the hands went where the plan had them
    if r["request"]["task"] == "bin" and r["executed"]:
        out["bins"] = True
    if (m.get("nearer") or {}).get("on"):
        out["nearer"] = True
    return out


def row(r):
    """What the readers need of a run."""
    return dict(candidate7.row(r), steps=acted(r))


def lines(batch):
    """[(parameters, status, tries, commit, {condition: row})], the last line of every job. Read one by one, because 600 jobs have 200 MB. Raises where a run is no score (trial8.checked)."""
    from simq import store
    out, path = {}, store.HOME / "results" / f"{batch}.jsonl"
    with open(path if path.exists() else "/dev/null") as f:                         # a list without a line is refused by ``results``
        for text in f:
            x = json.loads(text)
            if x["status"] == "done":
                trial8.checked(x, "drawn" if "wrist" in x["params"] else "first")
            out[x["job"]] = x["params"], x["status"], x.get("attempt", 1), x["commit"], {r["condition"]["name"]: row(r) for r in x["record"]["runs"]} if x["status"] == "done" else {}
    return [*out.values()]


def results(batch, want, ran=None):
    """{side: {(set, index, condition): row}} of a finished list. Its commit goes into the set ``ran``. Raises where the batch is not this list, where a job is missing, or where a job without a result has had one try
    only. After the second one it counts against this candidate: not delivered if it is a job of r8, delivered if it is one of r6 (the rule of the lead for claims)."""
    text = lambda p: json.dumps(json.loads(json.dumps(p)), sort_keys=True)
    want, got = {text(p): p for p in want}, {text(x[0]): x for x in lines(batch)}
    if odd := got.keys() - want.keys():
        raise ValueError(f"{batch} has {len(odd)} jobs that are not in this list")
    if lack := want.keys() - got.keys():
        raise ValueError(f"{batch} is not finished: {len(lack)} of {len(want)} jobs have no result")
    if len(commits := {x[3] for x in got.values()}) > 1:
        raise ValueError(f"{batch} ran from more than one commit")
    if ran is not None:
        ran |= commits
    if early := [f"{x[0]['set']} {x[0]['index']}" for x in got.values() if x[1] != "done" and x[2] < 2]:
        raise ValueError(f"{len(early)} jobs of {batch} have no result after one try: {', '.join(early)}. First python -m simq retry {batch}")
    out, lost = {side: {} for side in ARMS}, []
    for t, p in want.items():
        side = next(k for k, v in ARMS.items() if text(v["planner"]) == text(p["planner"]) and text(v["options"]) == text(p["options"]))
        lost += [f"{side} {p['set']} {p['index']} ({got[t][1]})"] * (got[t][1] != "done")
        for c in p["conditions"]:
            r = got[t][4].get(c)
            out[side][p["set"], p["index"], c] = r or dict(ok=side == "r6", press=0., refusal=None, broke=got[t][1], cause="no result", final=None, task="?", familiar=None, end_s=0., think_s=0., steps={}, first="the job has no result")
    print(f"{batch}: {len(want)} jobs, commit {commits.pop()[:9]}" + f"; without a result after two tries, counted against this candidate: {', '.join(lost)}" * bool(lost))
    return out


def copied(rows):
    """The runs of an arm without a second look once more under the names of the turned camera: both cameras give it the same picture (python -m plant.same8 check turned, and `read joint` shows it on 30 requests)."""
    return {(s, i, TURNED[c]): r for (s, i, c), r in rows.items() if c in TURNED}


# --- two sides ------------------------------------------------------------------------------------------
def compare(a, b, conditions, where=lambda k: True, title="", old="round 6", names=True):
    """Prints both sides by condition, and with `names` every won and lost request -> {condition: counts}. A condition with the turned camera stands in brackets behind its own where both are there."""
    keys, out = [k for k in b if k in a and where(k)], {}
    name = lambda k: f"{b[k]['task'] if b[k]['task'] != '?' else a[k]['task']} {k[0]} {k[1]}"
    by = lambda k: "".join(f", {s} {'acts' if on else 'only looks or thinks'}" for s, on in b[k]["steps"].items()) or ", no step acts"
    print(f"\n{title}{old} -> this candidate, {len({k[:2] for k in keys})} requests")
    for c in conditions:
        z = out[c] = count(a, b, [k for k in keys if k[2] == c])
        homes = ["+".join(str(sum(s[k]["ok"] for k in keys if k[2] == c and b[k]["familiar"] is home)) for home in (True, False)) for s in (a, b)]
        print(f"{c}: {told(z)} (familiar+unfamiliar {homes[0]} -> {homes[1]})")
        if not names:
            continue
        for k in z["won"]:
            print(f"  won  {name(k)}{by(k)}. {old.capitalize()}: {a[k]['refusal'] or a[k]['cause']}, {a[k]['first']}")
        for k in z["lost"]:
            print(f"  LOST {name(k)}{by(k)}. Now: {b[k]['refusal'] or b[k]['cause']}, {b[k]['first']}")
        change = {}
        for k in z["won"] + z["lost"]:
            change[b[k]["task"]] = change.get(b[k]["task"], 0) + b[k]["ok"] - a[k]["ok"]
        print(f"  by task {', '.join(f'{t} {v:+d}' for t, v in sorted(change.items())) or 'no change'}")
    return out


def beside(n, m):
    """The two cameras in one line for each condition: n and m as `compare` gives them, m under the names of the turned camera."""
    print("\nboth cameras side by side, round 6 -> this candidate")
    for c, z in n.items():
        t = m.get(TURNED.get(c))
        print(f"{c}: with touch {z['touch'][0]} -> {z['touch'][1]}" + (f" (turned camera {t['touch'][0]} -> {t['touch'][1]})" if t else "") + f" of {z['of']}, no press above 10 N {z['gentle'][0]} -> {z['gentle'][1]}"
              + (f" (turned {t['gentle'][0]} -> {t['gentle'][1]})" if t else "") + f", delivered above 10 N {z['above_10N'][0]} -> {z['above_10N'][1]}" + (f" (turned {t['above_10N'][0]} -> {t['above_10N'][1]})" if t else ""))


def blame(a, b, cs=CONDITIONS):
    """Prints what each step did in the conditions cs -> {step: dict(requests, runs, won, lost)}, and the runs that differ although no step had a hand in them. On most requests more than one step acts, so the wins of
    two lines may be the same runs."""
    keys, out = [k for k in b if k in a and k[2] in cs], {}
    fault = [k for k in keys if not b[k]["steps"] and (a[k]["final"], a[k]["ok"], a[k]["refusal"]) != (b[k]["final"], b[k]["ok"], b[k]["refusal"])]
    for s in STEPS:
        mine = [k for k in keys if b[k]["steps"].get(s)]
        out[s] = z = dict(requests=len({k[:2] for k in mine}), runs=len(mine), won=sum(b[k]["ok"] and not a[k]["ok"] for k in mine), lost=sum(a[k]["ok"] and not b[k]["ok"] for k in mine))
        press, idle = [sum(hard(x[k]) for k in mine) for x in (a, b)], sum(b[k]["steps"].get(s) is False for k in keys)
        print(f"{s}: acts in {z['runs']} runs of {z['requests']} requests, {z['won']} won and {z['lost']} lost, delivered above 10 N {press[0]} -> {press[1]}" + f"; in {idle} more runs it only looks or thinks longer" * bool(idle))
    still = sum(not b[k]["steps"] for k in keys)
    print(f"no step acts, looks or thinks in {still} runs, and {still - len(fault)} of them end exactly as in round 6" + "".join(f"\n  FAULT: {b[k]['task']} {k[0]} {k[1]} {k[2]} differs, and no step acted" for k in fault))
    return out, fault


def judge(a, b):
    """The bars of the lead on the 600 requests, both cameras -> [(met, sentence)]"""
    z = count(a, b, [k for k in b if k[2] == TURNED["firstbuild"]])
    first, *others = candidate7.judge(a, {k: r for k, r in b.items() if k[2] in CONDITIONS})            # the presses are allowed for the four conditions with the moved camera
    return [first, (z["touch"][1] >= TURNED_BAR, f"{TURNED['firstbuild']}: {z['touch'][1]} of {z['of']} with touch, at least {TURNED_BAR} asked for, round 6 had {z['touch'][0]}"), *others]


# --- reading ------------------------------------------------------------------------------------------
def earlier():
    """What ran before on used requests: ({key: row} of arms that are this candidate on their tasks, {key: row} of candidate 7, {key: {step: row}} of the steps of round 7 alone)."""
    alike = lambda rows: {k: dict(r, final=(r["path"] or [None] * 2)[1]) for k, r in rows.items() if not r.get("copy")}
    bins = {tuple(k) for k in trial8.known("bins")["run"]}
    seven, look = map(alike, trial8.rows("sight", trial8.known("sight")["batch"]))
    look.update(alike(trial8.rows("near", trial8.known("near")["batch"])[0]))
    same = {k: r for k, r in look.items() if r["task"] != "bin"} | {k: r for k, r in alike(trial8.rows("bins", trial8.known("bins")["batch"])[1]).items() if k[:2] in bins}
    for what, want in (("joint", candidate7.joint()), ("together", candidate7.together())):
        seven.update(candidate7.results(candidate7.noted()[what]["batch"], want)["r7"])
    alone = {}
    for step in ("dry", "carton", "loft", "deeper"):
        for k, r in alike(trial7.rows(step, trial7.known(step)["batch"])[1]).items():
            alone.setdefault(k, {})[step] = r
    return same, seven, alone


def read_joint(batch):
    both = results(batch, joint())
    a, b = both["r6"], both["r8"]
    state = lambda r: (r["final"], r["ok"], r["refusal"])
    twice = [k for k in a if k[2] in TURNED and state(a[k]) != state(a[(*k[:2], TURNED[k[2]])])]
    n = compare(a, b, CONDITIONS, title="joint trial on 30 USED requests of fresh7, ")
    m = compare(a, b, TURNED.values(), title="the same with the turned camera, ")
    beside(n, m)
    print()
    by, fault = blame(a, b, (*CONDITIONS, *TURNED.values()))
    rest(a, b)
    print(f"round 6 ends in the same state under both cameras in {60 - len(twice)} of 60 pairs of runs" + "".join(f"; not {a[k]['task']} {k[1]} {k[2]}" for k in twice))
    same, seven, alone = earlier()
    kept = [k for k in b if k in same]
    odd = [k for k in kept if state(b[k]) != state(same[k])]
    print(f"where the same arm has run before, {len(kept)} runs: {len(kept) - len(odd)} end in the same state" + "".join(f"; NOT {b[k]['task']} {k[1]} {k[2]}, delivered {same[k]['ok']} -> {b[k]['ok']}" for k in odd))
    old = {**seven, **copied(seven)}
    c = compare({k: dict(r, first=r.get("first") or r["cause"]) for k, r in old.items()}, b, (*CONDITIONS, *TURNED.values()), title="what round 8 changes, on those of the 30 that candidate 7 has run, ", old="candidate 7")
    lost, pairs = [k for k in b if a[k]["ok"] and not b[k]["ok"]], {}
    for k, steps in ((k, alone.get(k, alone.get((*k[:2], {v: c for c, v in TURNED.items()}.get(k[2])), {}))) for k in b):
        for s, r in steps.items():
            if r["ok"] and not b[k]["ok"] and b[k]["steps"].get("sight") and b[k]["steps"].get(s):
                pairs.setdefault(s, []).append(k)
    print(f"lost against round 6: {len(lost)} of {len(b)} runs, six conditions. Lost where sight acts together with a step of round 7 that delivers the same run by itself: " + ("; ".join(f"{s} {len(v)}: {', '.join(f'{k[1]} {k[2]}' for k in v)}" for s, v in pairs.items()) or "none")
          + f". THE STEPS {'DISTURB EACH OTHER: the lists of the gate wait' if any(len(v) > 1 for v in pairs.values()) else 'do not disturb each other by the rule'}")
    return dict(noted()["joint"], batch=batch, counts=numbers({**n, **m}), steps=by, faults=fault, two_cameras_differ=twice, ran_before=dict(runs=len(kept), other=odd), against_candidate7=numbers(c), pairs=pairs)


def read_drawn(batch):
    from bodies import LEFT_OUT
    print("LEFT OUT of the runs with the drawn wrist. Nothing of it is built, and all of this makes a real one worse:", *LEFT_OUT, sep="\n  ")
    b, some, out = results(batch, drawn())["r8"], ("none", "firstbuild", TURNED["firstbuild"]), {}
    for side, name in (("r6", "round 6"), ("r7", "candidate 7")):
        a = {k: r for k, r in candidate7.results(f"p3l-drawn-{side}", candidate7.drawn(side))[side].items() if k[0] == "dev150"}
        a.update(copied(a))
        out[side] = numbers(compare(a, b, some, title="robot as drawn, dev150, ", old=name))
        rest({k: a[k] for k in b}, b)
    return dict(batch=batch, against_round6=out["r6"], against_candidate7=out["r7"])


def read_gate(batch, second, seven=None):
    ran = set()
    b, a = results(batch, full(), ran)["r8"], candidate7.stored()
    t = results(second, turned(), ran)["r8"]
    if len(ran) > 1:
        raise ValueError(f"{batch} and {second} ran from two commits: {', '.join(sorted(ran))}")
    if a.keys() != b.keys() or {c: sum(r["ok"] for k, r in a.items() if k[2] == c) for c in CONDITIONS} != WAS or [sum(hard(r) for k, r in a.items() if k[0] in g) for g in GROUPS] != [*PRESSED.values()]:
        raise ValueError("The stored rows of round 6 are not those of the table in STATUS.md and of the bars")
    a, b, cams, n = {**a, **copied(a)}, {**b, **t}, [*TURNED.values()], {}
    n["all"] = compare(a, b, CONDITIONS, title="all four sets, ")
    n["all, turned camera"] = compare(a, b, cams, title="all four sets, turned camera, ")
    beside(n["all"], n["all, turned camera"])
    for some in [(s,) for s in SETS] + [*GROUPS]:
        key = "+".join(some)
        n[key] = compare(a, b, [*CONDITIONS, *cams], lambda k: k[0] in some, f"{' and '.join(some)}, ", names=False)
        old, new = (sum(z["above_10N"][i] for c, z in n[key].items() if c in CONDITIONS) for i in (0, 1))
        gentle = [sum(z["gentle"][i] for c, z in n[key].items() if c in CONDITIONS) for i in (0, 1)]
        tilt = [sum(n[key][c]["above_10N"][i] for c in cams) for i in (0, 1)]
        print(f"  over the four conditions, {sum(z['of'] for c, z in n[key].items() if c in CONDITIONS)} runs: no press above 10 N {gentle[0]} -> {gentle[1]}, delivered above 10 N {old} -> {new}; turned camera, two conditions, delivered above 10 N {tilt[0]} -> {tilt[1]}")
    again = {k[:2]: s for k in b for s in ("spoon", "nearer") if b[k]["steps"].get(s)}
    names = ", ".join(f"{x} {i}" for x, i in sorted(again)) or "none"
    n["without"] = compare(a, b, [*CONDITIONS, *cams], lambda k: k[:2] not in again, f"without the {len(again)} requests on which reread or nearer acted ({names}; nearer is not in this candidate), ", names=False)
    print()
    by, fault = blame(a, b)
    print("over all six conditions:")
    rest(a, b)
    if seven:
        c = candidate7.results(seven, candidate7.full())["r7"]
        n["candidate 7"] = compare({**c, **copied(c)}, b, [*CONDITIONS, *cams], title="what round 8 changes, all four sets, ", old="candidate 7")
    bar = judge(a, b)
    print("\nTHE GATE, no claim:")
    for good, text in bar:
        print(f"  {'met   ' if good else 'MISSED'} {text}")
    print(f"{'ALL BARS MET' if all(x for x, _ in bar) else 'THE GATE IS NOT PASSED'}. {OPEN}")
    return dict(batches=[batch, second], counts={k: numbers(z) for k, z in n.items()}, steps=by, faults=fault, without=sorted(again), bar=[f"{'met' if good else 'MISSED'}: {text}" for good, text in bar])


def read(what, *given):
    write = given[-1] == "write"
    batches = given[:-1] if write else given
    say(AS_DRAWN * (what == "drawn"))
    more = dict(joint=read_joint, drawn=read_drawn, gate=read_gate)[what](*batches)
    if write:
        note(**{what: more})


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    lists = dict(joint=joint, drawn=drawn, full=full, turned=turned)
    if what in lists:
        for x in lists[what]():
            print(json.dumps(x))
    elif what == "steps":
        print(SAID, *(f"{k}: {v}" for k, v in {**STEPS, **OUT}.items()), sep="\n")
    elif what == "draw":
        if "joint" in noted():
            raise SystemExit("The 30 requests are drawn already")
        note(about="The lists of plant/candidate8.py that are not a trial of one step. Everything simulated. The 30 requests of the joint trial were all used before", joint=dict(run=draw()))
    elif what in ("read", "say"):
        dict(read=read, say=say)[what](*given)
    else:
        print(__doc__)
