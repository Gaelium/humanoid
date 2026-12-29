"""The third candidate of package 3: the one of round 6 (plant/candidate6.py, verified on once02 and once03, and not changed here) with the steps of round 7 that stayed. For the camera only. Its lists and
how each of them is read. Everything simulated.

    python -m plant.candidate7 steps              every step that stayed, with the sentence on its trial (STEPS below)
    python -m plant.candidate7 draw               writes plant/jobs/r7/candidate7.json: the 30 requests of the joint trial. COMMIT IT before the next line
    python -m plant.candidate7 joint              round 6 and this candidate on them, four conditions, 60 jobs. Entry score.run:one
    python -m plant.candidate7 together           this candidate on the 40 requests on which a step acted in its own trial, 40 jobs. Entry score.run:one
    python -m plant.candidate7 drawn r6|r7        one side on the robot as drawn, 90 jobs: dev150 0 to 59 under none and firstbuild, and the 30 requests of bodies.trial fresh under firstbuild. Entry bodies.trial:one
    python -m plant.candidate7 full               this candidate on dev150, once01, once02 and once03, four conditions, 600 jobs. Entry score.run:one. Its bars are BARS and PRESSED below
    python -m plant.candidate7 read joint|together|full BATCH [write]
    python -m plant.candidate7 read drawn BATCH_OF_R6 BATCH_OF_R7 [write]      write: puts the counts into plant/jobs/r7/candidate7.json
    python -m plant.candidate7 say                what stands beside every number of this candidate

Out of round 7: press, press2 and beside missed their bars. far, near, over, both and shelf were not tried: far, both and shelf need press or press2, near and over need far (plant/jobs/r7, one file for each).

THE RULE OF THE JOINT TRIAL, written down on 29 December 2026 before any of its requests was drawn, planned with this candidate or run. From the public block fresh7 (score/sets.py) drop every request that a
step of this round has run (plant/jobs/r7). Order the rest of each of the 15 tasks by sha256("round7|joint|fresh7|INDEX") and take the first in a familiar room and the first in an unfamiliar one; where a task has
none of one kind left, the second of the other. A request that is refused or fails for another reason stays in. WHAT DECIDES: a run that round 6 delivers and this candidate does not is a loss. A step is to
blame for it if the record says that it acted there (``acted``). A step that is to blame for two lost runs or more goes out. A loss, or another end state, where no step acted is a fault of the code.
WHAT IT CAN'T SHOW: dry, loft, deeper and spoon were planned on every unused request of their tasks and have run wherever they act. So on the 30 only carton can act, and the 30 say whether anything else moves.
Whether the steps disturb each other where they act is the question of the list ``together``: every run has to end exactly as in the trial of the step alone.
"""
from collections import Counter
import hashlib
import json
import sys

from . import candidate, candidate6, same7, trial7

NAME = "p3l-r7"
OPTIONS = dict(candidate.OPTIONS, centre=dict(share=.03))
PLANNER = dict(camera=dict(candidate6.PLANNER["camera"], force=dict(box=20), dry=True, loft=True, deeper=True, reread=True, handle=True))
ARMS = dict(r6=dict(options=candidate.OPTIONS, planner=candidate6.PLANNER["camera"]), r7=dict(options=OPTIONS, planner=PLANNER["camera"]))
STEPS = dict(          # on fresh requests, runs under four conditions, delivered with touch. tests/test_candidate7.py holds every count against plant/jobs/r7
    dry="A palm brush is held higher above its wet stock. It acts on 12 of the 66 fresh brushes looked at, all in unfamiliar rooms: 3 runs won and 0 lost of 48.",
    carton="The hand that takes a carton over gives way while its jaws close, and both hands squeeze with 20 N. It acts on 20 of the 23 fresh hand-overs looked at: 4 runs won and 0 lost of 80, above 10 N 9 to 0.",
    loft="Where a level hand would hold a scrubber, the planner first asks for grasps 6 mm higher than its usual ones. It acts on 6 of the 66 fresh scrubbers looked at, all in unfamiliar rooms: 7 runs won and 0 lost of 24. "
         "4 of the 5 changed plans hold the scrubber with a hand inclined by 46 degrees and as low over the worktop as the level hand was, within 1 mm, and 6 of the 7 wins are theirs. So it may be the other grasp that helps, not more height.",
    deeper="NOT SHOWN. A level hand that squeezed a round article out opens, goes in and closes again. It acts on 2 of the 216 fresh requests looked at: 0 runs won and 0 lost of 8. It stays because nothing was lost.",
    spoon="NOT SHOWN. A spoon without a plan is looked for once more, after a second reading of the picture, and held by the end of its handle (the switches reread and handle). It acts on 0 of the 51 fresh spoons "
          "looked at, so nothing ran: 0 runs won and 0 lost of 0. It stays because nothing was lost.")
SETS, CONDITIONS = same7.SETS, candidate.CONDITIONS
GROUPS = ("once02", "once03"), ("dev150", "once01")
BARS = dict(none=548, mid=538, firstbuild=513) | {"firstbuild-high": 511}          # delivered with touch of 600: the orders of the lead of 29 December 2026, 06:30 UTC, written before any trial of the round
PRESSED = dict(zip(GROUPS, (93, 110)))                                             # delivered runs above 10 N, at most, of 1,200
WAS = dict(none=548, mid=530, firstbuild=493) | {"firstbuild-high": 511}           # round 6 in the stored lists
FILE = trial7.OUT / "candidate7.json"
SAID = ("Simulated, camera, one generator of rooms, body outboard155. The jaws squeeze round articles with 22 N, dishes with 11, bins with 16, cartons with 20 and the end of a spoon's handle with 15, and nothing can break in the "
        "simulation")
OPEN = "All four sets are known to the authors of the steps, so this is a gate and no claim"
AS_DRAWN = ("THIS LIST RAN ON THE ROBOT AS DRAWN: printed hand, drawn wrist with its weight and size, and the reading of a force sensor with noise, not an ideal one. What the next sentences say about the force reading "
            "and about 92 g belongs to the simple robot of the other lists. ")
EXPECTED = dict(
    joint="Written before the draw. 30 requests, 23 to 27 of them with a plan. carton acts on the 2 hand-overs, no other step on anything. Every other run ends in the very state of round 6. Of 120 runs 0 or 1 won, none lost.",
    together="Written before the list ran. 40 requests, 160 runs, all of them end in the state of the trial of their step alone.",
    drawn="Written before either list ran. The robot as drawn loses cartons at the hand-over and holds the pressure of a wipe badly (the trials of carton and loft). Of 60 development requests round 6 delivers 50 to 53 without errors "
          "and 43 to 48 as a first build, and this candidate 0 to 2 and 1 to 4 more. Of the 30 others 19 to 22, and 0 to 2 more. Lost: 0 to 2 runs, scrubbers most likely.",
    full="Written before the list ran. The studies found the steps on these requests, and by their counts as a first build dry wins 6, carton 4, deeper 3, loft 0 to 3 and spoon 1. That is 505 to 510 of 600, UNDER the bar of 513. At mid "
         "carton wins 2 and spoon 1: about 533, UNDER the bar of 538. Without errors 548 or 549, with the hands too high 515 to 520: both bars met. Presses as in round 6 or a few fewer, 88 to 93 and 104 to 110: met, "
         "with little to spare. The bars were set for a round that had far, near, both and shelf as well.")


def assumes():
    """What this candidate takes for true without having seen it, as sentences. Those that round 6 did not need come first."""
    from score import controllers
    new, old = (controllers.assumes(dict(ARMS[k]["options"], planner=ARMS[k]["planner"]), "camera") for k in ("r7", "r6"))
    return [x for x in new if x not in old] + old


def say(robot=""):
    """robot: what a list ran on, where that is not the simple robot of the other lists."""
    print(f"{SAID}. {OPEN}. {robot}{candidate6.LIMITS}")
    for x in assumes():
        print(f"ASSUMED: {x}")


# --- lists --------------------------------------------------------------------------------------------
def draw():
    """[[set, index], ...], two of each task, by THE RULE OF THE JOINT TRIAL."""
    from score import sets
    gone, pool = {tuple(x) for k in trial7.STEPS for x in trial7.known(k).get("run", ())}, {}
    for i, c in enumerate(sets.read("fresh7")["cases"]):
        if ("fresh7", i) not in gone:
            pool.setdefault((c["task"], c["cell"] in sets.FAMILIAR), []).append((hashlib.sha256(f"round7|joint|fresh7|{i}".encode()).hexdigest(), i))
    out = []
    for task in same7.FULL:
        near, far = (sorted(pool.get((task, home), [])) for home in (True, False))
        out += (near[:1] + far[:1] + near[1:] + far[1:])[:2]
    return [["fresh7", i] for _, i in out]


def noted():
    return json.loads(FILE.read_text()) if FILE.exists() else {}


def note(**more):
    z = dict(noted(), **more)
    FILE.write_text("{\n" + ",\n".join(f" {json.dumps(k)}: {json.dumps(v)}" for k, v in z.items()) + "\n}\n")


def job(side, name, index, conditions=CONDITIONS, **more):
    return dict(set=name, index=index, controller="camera", conditions=list(conditions), contacts="all", **ARMS[side], **more)


def joint():
    return [job(side, *k) for k in noted()["joint"]["run"] for side in ARMS]


def alone():
    """{(set, index): step} of the requests on which a step acted in its own trial."""
    return {tuple(k): step for step in STEPS for k in trial7.known(step)["run"]}


def together():
    return [job("r7", *k) for k in alone()]


def drawn(side):
    import bodies
    from bodies import model, trial
    robot = bodies.DESIGNS["drawn"]
    fresh = trial.drawn(json.loads((model.DATA / trial.FRESH).read_text())["used"])
    return [job(side, "dev150", i, trial.CHECKED, **robot) for i in range(60)] + [job(side, *k, ["firstbuild"], **robot) for k in fresh]


def full():
    return [job("r7", name, i) for name in SETS for i in range(150)]


# --- one run --------------------------------------------------------------------------------------------
def acted(r):
    """{step: True where it changed what the robot did, False where it only made it think longer}, by the record of a run."""
    m, out = r["metrics"], {}
    for k in ("dry", "loft"):
        if m.get(k) and (m[k].get("on") or m[k].get("think_s")):
            out[k] = bool(m[k].get("on"))
    if r["request"]["task"] == "handoff" and "now" in (m.get("force") or {}):
        out["carton"] = True
    if m.get("deeper"):
        out["deeper"] = True
    if m.get("reread"):                         # asked of every request without a plan. It acts where that gave one
        out["spoon"] = bool(r["executed"])
    return out


def row(r):
    """What the readers need of a run."""
    from score import verdict, why
    m, ok = r["metrics"], bool(r["delivered_with_touch"])
    return dict(ok=ok, press=(verdict.press_N(r) or 0.) if r["executed"] else 0., refusal=r["refusal"], broke=m.get("broke"), cause=r["cause"], final=r["hashes"].get("final"), task=r["request"]["task"], familiar=r["request"]["familiar"],
                end_s=m.get("end_s") or 0., think_s=(m.get("notes") or {}).get("think_s", 0.), steps=acted(r), first="" if ok else "; then ".join(f"{t:.1f} s {w}" for t, _, w in why.first(r)[1][:2]))


def lines(batch):
    """[(parameters, status, tries, commit, {condition: row})], the last line of every job. Read one by one, because 600 jobs have 180 MB."""
    from simq import store
    out = {}
    with open(store.HOME / "results" / f"{batch}.jsonl") as f:
        for text in f:
            x = json.loads(text)
            out[x["job"]] = x["params"], x["status"], x.get("attempt", 1), x["commit"], {r["condition"]["name"]: row(r) for r in x["record"]["runs"]} if x["status"] == "done" else {}
    return [*out.values()]


def results(batch, want):
    """{side: {(set, index, condition): row}} of a finished list. Raises where the batch is not this list, where a job is missing, or where a job without a result has had one try only. After the second one it
    counts against this candidate: not delivered if it is a job of r7, delivered if it is one of r6 (the rule of the lead for claims)."""
    text = lambda p: json.dumps(json.loads(json.dumps(p)), sort_keys=True)
    want, got = {text(p): p for p in want}, {text(x[0]): x for x in lines(batch)}
    if odd := got.keys() - want.keys():
        raise ValueError(f"{batch} has {len(odd)} jobs that are not in this list")
    if lack := want.keys() - got.keys():
        raise ValueError(f"{batch} is not finished: {len(lack)} of {len(want)} jobs have no result")
    if len(commits := {x[3] for x in got.values()}) > 1:
        raise ValueError(f"{batch} ran from more than one commit")
    if early := [f"{x[0]['set']} {x[0]['index']}" for x in got.values() if x[1] != "done" and x[2] < 2]:
        raise ValueError(f"{len(early)} jobs of {batch} have no result after one try: {', '.join(early)}. First python -m simq retry {batch}")
    out = {side: {} for side in ARMS}
    for t, p in want.items():
        side = next(k for k, v in ARMS.items() if text(v["planner"]) == text(p["planner"]) and text(v["options"]) == text(p["options"]))
        for c in p["conditions"]:
            r = got[t][4].get(c)
            out[side][p["set"], p["index"], c] = r or dict(ok=side == "r6", press=0., refusal=None, broke=got[t][1], cause="no result", final=None, task="?", familiar=None, end_s=0., think_s=0., steps={}, first="the job has no result")
    print(f"{batch}: {len(want)} jobs, commit {commits.pop()[:9]}")
    return out


def stored():
    """The runs of round 6 on the four open sets, from the lists of the queue that plant/same7.py names."""
    out = {}
    for batch in dict.fromkeys(same7.STORED["camera"].values()):
        for p, status, _, _, runs in lines(batch):
            if status == "done" and p["controller"] == "camera" and same7.STORED["camera"].get(p["set"]) == batch and {k: p.get(k) for k in ARMS["r6"]} == ARMS["r6"]:
                out.update({(p["set"], p["index"], c): r for c, r in runs.items()})
    return out


# --- two sides ------------------------------------------------------------------------------------------
def hard(r):
    from score import verdict
    return r["ok"] and r["press"] > verdict.PRESS_N


def count(a, b, keys):
    """Counts and names over the runs ``keys``. gentle: delivered without a press above 10 N."""
    keys = sorted(keys)
    two = lambda f: [sum(map(f, (z[k] for k in keys))) for z in (a, b)]
    return dict(of=len(keys), touch=two(lambda r: r["ok"]), above_10N=two(hard), gentle=two(lambda r: r["ok"] and not hard(r)), won=[k for k in keys if b[k]["ok"] and not a[k]["ok"]], lost=[k for k in keys if a[k]["ok"] and not b[k]["ok"]])


def told(z):
    return f"with touch {z['touch'][0]} -> {z['touch'][1]} of {z['of']}, no press above 10 N {z['gentle'][0]} -> {z['gentle'][1]}, delivered above 10 N {z['above_10N'][0]} -> {z['above_10N'][1]}"


def compare(a, b, conditions, where=lambda k: True, title=""):
    """Prints both sides by condition, with every won and lost request by name -> {condition: counts}"""
    keys, out = [k for k in b if k in a and where(k)], {}
    name = lambda k: f"{b[k]['task'] if b[k]['task'] != '?' else a[k]['task']} {k[0]} {k[1]}"
    by = lambda k: "".join(f", {s} {'acts' if on else 'only thinks longer'}" for s, on in b[k]["steps"].items()) or ", no step acts"
    print(f"\n{title}round 6 -> this candidate, {len({k[:2] for k in keys})} requests")
    for c in conditions:
        z = out[c] = count(a, b, [k for k in keys if k[2] == c])
        homes = ["+".join(str(sum(s[k]["ok"] for k in keys if k[2] == c and b[k]["familiar"] is home)) for home in (True, False)) for s in (a, b)]
        print(f"{c}: {told(z)} (familiar+unfamiliar {homes[0]} -> {homes[1]})")
        for k in z["won"]:
            print(f"  won  {name(k)}{by(k)}. Round 6: {a[k]['refusal'] or a[k]['cause']}, {a[k]['first']}")
        for k in z["lost"]:
            print(f"  LOST {name(k)}{by(k)}. Now: {b[k]['refusal'] or b[k]['cause']}, {b[k]['first']}")
        change = Counter({t: 0 for t in {b[k]["task"] for k in z["won"] + z["lost"]}})
        for k in z["won"] + z["lost"]:
            change[b[k]["task"]] += b[k]["ok"] - a[k]["ok"]
        print(f"  by task {', '.join(f'{t} {v:+d}' for t, v in sorted(change.items())) or 'no change'}")
    return out


def blame(a, b):
    """Prints what each step did -> {step: dict(requests, won, lost)}, and the runs that differ although no step had a hand in them."""
    out, fault = {}, [k for k in b if k in a and not b[k]["steps"] and (a[k]["final"], a[k]["ok"], a[k]["refusal"]) != (b[k]["final"], b[k]["ok"], b[k]["refusal"])]
    for s in STEPS:
        mine = [k for k in b if k in a and b[k]["steps"].get(s)]
        out[s] = z = dict(requests=len({k[:2] for k in mine}), runs=len(mine), won=sum(b[k]["ok"] and not a[k]["ok"] for k in mine), lost=sum(a[k]["ok"] and not b[k]["ok"] for k in mine))
        press = [sum(hard(s_[k]) for k in mine) for s_ in (a, b)]
        thinks = len({k[:2] for k in b if b[k]["steps"].get(s) is False})
        print(f"{s}: acts on {z['requests']} requests, {z['won']} runs won and {z['lost']} lost of {z['runs']}, delivered above 10 N {press[0]} -> {press[1]}" + f"; {thinks} more requests where it only thinks longer" * bool(thinks))
    still = sum(not b[k]["steps"] for k in b if k in a)
    print(f"no step acts or thinks in {still} runs, and {still - len(fault)} of them end exactly as in round 6" + "".join(f"\n  FAULT: {b[k]['task']} {k[0]} {k[1]} {k[2]} differs, and no step acted" for k in fault))
    return out, fault


def rest(a, b):
    """New refusals, broken programs, lost jobs, and how long it takes."""
    for word, ks in (("newly refused", [k for k in b if b[k]["refusal"] and not a[k]["refusal"]]), ("refused before and planned now", [k for k in b if a[k]["refusal"] and not b[k]["refusal"] and not b[k]["broke"]]),
                     ("broken or without a result", [k for k in b if b[k]["broke"]]), ("the same in round 6", [k for k in b if a[k]["broke"]])):
        print(f"{word}: {len(ks)} runs" + "".join(f"; {b[k]['task']} {k[0]} {k[1]} {k[2]}" for k in ks))
    both = [k for k in b if a[k]["ok"] and b[k]["ok"]]
    if both:
        print(f"where both deliver, {len(both)} runs: {sum(b[k]['end_s'] - a[k]['end_s'] for k in both) / len(both):+.1f} s on average; longest run {max(b[k]['end_s'] for k in both):.0f} s, longest thinking of all runs {max(r['think_s'] for r in b.values()):.0f} s")


def numbers(z):
    return {c: dict(x, won=[k[:2] for k in x["won"]], lost=[k[:2] for k in x["lost"]]) for c, x in z.items()}


def judge(a, b):
    """The bars of the lead on the 600 requests -> [(met, sentence)]"""
    out = []
    for c in ("firstbuild", "mid", "none", "firstbuild-high"):
        z = count(a, b, [k for k in b if k[2] == c])
        out.append((z["touch"][1] >= BARS[c], f"{c}: {z['touch'][1]} of {z['of']} with touch, at least {BARS[c]} asked for, round 6 had {z['touch'][0]}"))
    for group, most in PRESSED.items():
        z = count(a, b, [k for k in b if k[0] in group])
        out.append((z["above_10N"][1] <= most, f"{' and '.join(group)}: {z['above_10N'][1]} delivered runs above 10 N of {z['of']}, at most {most} allowed, round 6 had {z['above_10N'][0]}"))
    return out


def read(what, *given):
    write = given[-1] == "write"
    batches = given[:-1] if write else given
    say(AS_DRAWN * (what == "drawn"))
    if what == "drawn":
        from bodies import LEFT_OUT
        print("LEFT OUT of the runs with the drawn wrist. Nothing of it is built, and all of this makes a real one worse:", *LEFT_OUT, sep="\n  ")
    if what == "together":
        b = results(*batches, together())["r7"]
        a, step = {}, alone()
        for s in STEPS:
            if trial7.known(s)["run"]:
                a.update({k: dict(r, final=r["path"][1], press=r["press"] or 0., first=r["cause"]) for k, r in trial7.rows(s, trial7.known(s)["batch"])[1].items()})
        same = [k for k in b if (a[k]["final"], a[k]["ok"], a[k]["refusal"]) == (b[k]["final"], b[k]["ok"], b[k]["refusal"])]
        print(f"{len(same)} of {len(b)} runs end exactly as in the trial of their step alone" + "".join(f"\n  {step[k[:2]]}: {b[k]['task']} {k[0]} {k[1]} {k[2]} differs, delivered {a[k]['ok']} -> {b[k]['ok']}" for k in sorted(set(b) - set(same))))
        more = dict(batch=batches[0], runs=len(b), same=len(same), other=[k for k in b if k not in same])
    elif what == "joint":
        both = results(*batches, joint())
        a, b = both["r6"], both["r7"]
        n = compare(a, b, CONDITIONS, title="joint trial on 30 fresh requests, ")
        by, fault = blame(a, b)
        rest(a, b)
        out = [s for s, z in by.items() if z["lost"] >= 2]
        print(f"to blame for two lost runs or more, and out: {', '.join(out) or 'no step'}")
        more = dict(noted()["joint"], batch=batches[0], counts=numbers(n), steps=by, faults=fault, out=out)
    elif what == "drawn":
        a, b = (results(batch, drawn(side))[side] for batch, side in zip(batches, ARMS))
        n = dict(dev150=compare(a, b, ("none", "firstbuild"), lambda k: k[0] == "dev150", "robot as drawn, dev150, "), others=compare(a, b, ("firstbuild",), lambda k: k[0] != "dev150", "robot as drawn, the 30 requests of bodies.trial fresh, "))
        by, fault = blame(a, b)
        rest(a, b)
        more = dict(batches=batches, counts={k: numbers(z) for k, z in n.items()}, steps=by, faults=fault)
    elif what == "full":
        b, a = results(*batches, full())["r7"], stored()
        if a.keys() != b.keys() or {c: sum(r["ok"] for k, r in a.items() if k[2] == c) for c in CONDITIONS} != WAS or [sum(hard(r) for k, r in a.items() if k[0] in g) for g in GROUPS] != [*PRESSED.values()]:
            raise ValueError("The stored rows of round 6 are not those of the table in STATUS.md and of the bars")
        n = {"+".join(g): compare(a, b, CONDITIONS, lambda k: k[0] in g, f"{' and '.join(g)}, ") for g in GROUPS}
        n["all"] = compare(a, b, CONDITIONS, title="all four sets, ")
        again = {k[:2] for k in b if b[k]["steps"].get("spoon")}
        n["without_reread"] = compare(a, b, CONDITIONS, lambda k: k[:2] not in again, f"without the {len(again)} requests on which reread acted ({', '.join(f'{x} {i}' for x, i in sorted(again)) or 'none'}), ")
        print()
        by, fault = blame(a, b)
        rest(a, b)
        bar = judge(a, b)
        print("\nTHE GATE, no claim:")
        for good, text in bar:
            print(f"  {'met   ' if good else 'MISSED'} {text}")
        print(f"{'ALL BARS MET' if all(x for x, _ in bar) else 'THE GATE IS NOT PASSED'}. {OPEN}")
        more = dict(batch=batches[0], counts={k: numbers(z) for k, z in n.items()}, steps=by, faults=fault, bar=[f"{'met' if good else 'MISSED'}: {text}" for good, text in bar])
    else:
        raise ValueError(f"read joint, together, drawn or full, not {what}")
    if write:
        note(**{what: more})


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    lists = dict(joint=joint, together=together, drawn=drawn, full=full)
    if what in lists:
        for x in lists[what](*given):
            print(json.dumps(x))
    elif what == "steps":
        print(SAID, *(f"{k}: {v}" for k, v in STEPS.items()), sep="\n")
    elif what == "draw":
        if "joint" in noted():
            raise SystemExit("The 30 requests are drawn already")
        note(about="The lists of plant/candidate7.py that are not a trial of one step. Everything simulated", joint=dict(run=draw()))
    elif what in ("read", "say"):
        dict(read=read, say=say)[what](*given)
    else:
        print(__doc__)
