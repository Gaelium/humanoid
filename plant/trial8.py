"""One tool for every trial of round 8: draw, plan both arms, keep what the step changes, write the lists, read them against the bar. Development only, everything simulated.

    python -m plant.trial8 order STEP             the requests that the step may look at, in the order of the rule. Names only
    python -m plant.trial8 plans STEP [N [M]]     planning alone, both arms, from the N-th to the M-th of them (of each task, for the step sight). Entry plant.trial8:plans, --timeout 7200
    python -m plant.trial8 choose STEP BATCH ...  reads these plans and writes plant/jobs/r8/STEP.json: on how many of how many the step acts, which are run, which had no plan. COMMIT IT before the next line
    python -m plant.trial8 jobs STEP              both arms on these requests. Entry score.run:one, --timeout 7200. One batch, one commit
    python -m plant.trial8 again STEP             the same requests with other hidden errors. Entry study10.again:one
    python -m plant.trial8 drawn STEP             the first 5 on the robot as drawn. Entry bodies.trial:one
    python -m plant.trial8 read STEP BATCH [write]     won, lost, presses, refusals and broken jobs by condition and by name, and the bar. write: puts the outcome into plant/jobs/r8/STEP.json
    python -m plant.trial8 look STEP again|drawn BATCH [write]      the same for these two lists, without a bar
    python -m plant.trial8 note STEP TEXT         one more sentence for plant/jobs/r8/STEP.json: why a request was lost
    python -m plant.trial8 keep STEP yes|no WHY   for a step that was NOT SHOWN, that is not tried, or that the lead decides
    python -m plant.trial8 state                  every step, and what the base arm of the next one has

The questions, the settings, the requests, the bars word for word, the expectations and the order stand in plant/plan8.json, committed before any fresh request was planned.

THE RULE. A step takes the requests of its tasks from those that nobody has run (plant/unused.py) and orders them by sha256("round8|STEP|SET|INDEX"). Both arms are planned.
  sight          of each of its 14 tasks the first 4 for which one of the arms has a plan, 56 in all. No more than 8 of a task are looked at; a task may then have fewer than 4
  near           all bowls and plates in this order until it acts on 20: the program, the squeeze, the places where the hands feel, or the refusal differ
  nearer, both   only requests without a plan: those of plan8.json (known_without_a_plan) and those that the steps under "finds" have found. It acts where it finds one. At most 20
  bins           the first 20 with a plan
A request that a step has run is gone for all others. One draw for each step: a file that is there is never written again.

HOW THE BARS ARE READ, fixed before the first draw.
  Counts are made over the four conditions of the plan. An arm with sight runs with the turned camera as well (mid-turned, firstbuild-turned), and that count stands in brackets behind the other one. It decides only where
  the bar says so: the step sight. An arm without sight can't tell the two cameras apart, so its run stands for both. Two exceptions, both to the harder side: a program that breaks is a broken job in whatever
  condition it breaks, and a step that is NOT SHOWN has lost something if it lost it with the turned camera alone.
  A run is newly delivered where the arm with the step delivers and the other one doesn't. For the refused requests at most one in five of these may press above 10 N; the old sentence is printed beside it.
  A job without a result after two tries counts against the step: not delivered if it is the step's, delivered if it belongs to the base. What pressed in it nobody knows, so its pair is in neither sum of presses.

Base arm: candidate 7 (plant/candidate7.py) with the steps that have stayed so far, in the order of the plan.
"""
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

import control

from . import candidate7, unused
from .trial7 import as_if, differs, gone, hard, merged, numbers, summary

PLAN = json.loads((Path(__file__).resolve().parent / "plan8.json").read_text())
STEPS, CONDITIONS, TURNED = PLAN["steps"], PLAN["conditions"], PLAN["turned"]
MAIN = "mid", "firstbuild"
EACH = 4            # requests in one job that plans
FIFTH = 5           # of so many newly delivered runs one may press
ENTRY = dict(first="score.run:one", again="study10.again:one", drawn="bodies.trial:one")


# --- what an arm is ---------------------------------------------------------------------------------
def arm(names):
    """The two halves of a job of score.run:one, for candidate 7 with these steps."""
    out = dict(options=candidate7.OPTIONS, planner=candidate7.PLANNER["camera"])
    for name in STEPS:
        if name in names:
            out = merged(out, {k: STEPS[name][k] for k in out})
    return out


def file(step):
    return unused.OUT / f"{step}.json"


def known(step):
    return json.loads(file(step).read_text()) if file(step).exists() else {}


def kept():
    """The steps that have stayed, by their files."""
    return [k for k in STEPS if known(k).get("kept")]


def arms(step):
    """(base arm, base arm with the step). Once a step has been chosen for, its base stays what it was then."""
    base = known(step).get("base")
    if base is None:
        if wait := [k for k in STEPS[step]["after"] if "kept" not in known(k)]:
            raise ValueError(f"{step} waits for {', '.join(wait)}")
        base = kept()
        if lack := [k for k in STEPS[step]["needs"] if k not in base]:
            raise ValueError(f"{step} is only tried on top of {', '.join(lack)}, which has not stayed")
    return base, (arm(base), arm([*base, step]))


def looks(one, task):
    """Does the robot of this arm look at its hands on this task?"""
    return bool(control.chosen(one["options"].get("sight", False), task))


def shut(step):
    """Raises as long as an option of an arm is a study: before package 2 has checked it no fresh request is planned (order of the lead of 30 December 2026, L1)."""
    from score import verdict
    if any(verdict.study(dict(options=dict(x["options"], planner=x["planner"]))) for x in arms(step)[1]):
        raise ValueError(f"{step}: an option of its arms is still a study (score/verdict.py). {PLAN['before']}")


# --- which requests ---------------------------------------------------------------------------------
def pool(step):
    """[(set, index)] that the step may look at, in the order of the rule."""
    s, free = STEPS[step], unused.left(but=step)
    some = {k for k, (task, _) in free.items() if task in s["tasks"]}
    if s.get("refused"):
        if lack := [k for k in s["finds"] if not known(k)]:
            raise ValueError(f"{step} also takes what {', '.join(lack)} will find without a plan: choose there first")
        some &= {tuple(k) for x in (PLAN["known_without_a_plan"], *(known(k).get("no_plan", ()) for k in s["finds"])) for k in x}
    return sorted(some, key=lambda k: hashlib.sha256(f"round8|{step}|{k[0]}|{k[1]}".encode()).hexdigest())


def groups(step, order):
    """The requests in the order in which they are looked at: one list, or one of each task."""
    if "each" not in STEPS[step]:
        return {"": order}
    task = unused.pool()
    return {t: [k for k in order if task[k][0] == t][:STEPS[step]["each"]["look"]] for t in STEPS[step]["tasks"]}


def planning(step, first=0, last=None):
    shut(step)
    s, (base, both) = STEPS[step], arms(step)
    last = int(last) if last else s.get("first")
    these = [k for some in groups(step, pool(step)).values() for k in some[int(first):last]]
    for k in range(0, len(these), EACH):
        yield dict(step=step, base=base, requests=these[k:k + EACH], arms=list(both), **{k: True for k in ("always", "refused") if s.get(k)})


def plans(p):
    """Entry for the queue. Plans the requests of a job as score.run does, both arms from the same picture. Nothing is simulated, and no error is drawn but those of the camera."""
    import time
    import bodies
    from score import conditions, controllers, sets
    out = []
    with bodies.using("outboard155"):
        for name, index in p["requests"]:
            q, t = sets.request(name, index), time.process_time()
            case = dict(controllers.brief(q, bodies.settings("outboard155", "broad"), 0), camera_mount=controllers.MOUNT)
            farther = [bool(control.chosen(x["planner"].get("nearer", False), q["task"])) for x in p["arms"]]
            frames = controllers.picture(case, q["room"], conditions.hidden(sets.salt(name), q, "camera"), **({"nearer": True} if any(farther) else {}))
            asked = lambda i: controllers.camera(case, *(frames if farther[i] else frames[:2]), **p["arms"][i]["planner"])
            before = asked(0)
            a = b = summary(before, p["arms"][0]["options"])
            if not (p.get("refused") and before.prog is not None):         # the planners of such a step are asked only where there is no plan
                b = summary(before if p["arms"][0]["planner"] == p["arms"][1]["planner"] else asked(1), p["arms"][1]["options"])
            out.append(dict(set=name, index=index, task=q["task"], cell=q["cell"], familiar=q["familiar"], a=a, b=b, acts=differs(a, b, p.get("always")), cpu_s=round(time.process_time() - t, 1)))
    return dict(plans=out)


def choose(step, *batches):
    """Fixes which requests are run, before any of them is."""
    from simq import store
    if file(step).exists():
        raise ValueError(f"{file(step).name} is there already: a step gets one draw")
    shut(step)
    order, rows, broken, base = pool(step), {}, [], None
    for name in batches:
        for x in store.results(name):
            p = x["params"]
            base = p["base"] if base is None else base              # what had stayed when the planning was asked for. Another step may have been read since
            if p["step"] != step or p["base"] != base or p["arms"] != json.loads(json.dumps([arm(base), arm([*base, step])])):
                raise ValueError(f"{name} planned another step or other arms")
            broken += [(name, p["requests"], x["status"])] * (x["status"] != "done")
            rows.update({(r["set"], r["index"]): r for r in (x.get("record") or {}).get("plans", ())})
    if broken:
        raise ValueError(f"Planning broke: {broken}")
    s, looked, run = STEPS[step], [], []
    for task, some in groups(step, order).items():
        take, mine, seen = s["each"]["take"] if task else s["take"], [], 0
        for k in some:
            if len(mine) == take:
                break
            if k not in rows:
                raise ValueError(f"{task or step}: {len(mine)} of {seen} looked at so far, {len(some)} may be: python -m plant.trial8 plans {step} {seen} {len(some)}")
            seen += 1
            mine += [k] * bool(rows[k]["acts"])
        looked, run = looked + some[:seen], run + mine
    run.sort(key=order.index)
    none = [k for k in order if k in rows and all(rows[k][x]["refusal"] for x in "ab")]
    z = dict(step=step, base=base or [], plans=list(batches), looked=len(looked), could=len(order), acts=len(run), refused={n: sum(bool(rows[k][n]["refusal"]) for k in looked) for n in "ab"},
             why=dict(Counter(w for k in run for w in rows[k]["acts"])), tasks=dict(Counter(rows[k]["task"] for k in run)), familiar=sum(rows[k]["familiar"] for k in run), run=run, no_plan=none)
    unused.OUT.mkdir(parents=True, exist_ok=True)
    save(step, z)
    print(f"{step}, on top of {', '.join(['candidate 7', *z['base']])}: it acts on {len(run)} of {len(looked)} requests looked at ({len(order)} could be), {z['tasks']}, {z['familiar']} in familiar rooms; what differs: {z['why']}. "
          f"No plan in either arm: {len(none)} of {len(rows)} planned")


def save(step, z):
    file(step).write_text("{\n" + ",\n".join(f" {json.dumps(k)}: {json.dumps(v)}" for k, v in z.items()) + "\n}\n")


# --- lists --------------------------------------------------------------------------------------------
def jobs(step, kind="first"):
    z, (_, both), task = known(step), arms(step), unused.pool()
    if "run" not in z:
        raise ValueError(f"First: python -m plant.trial8 choose {step} BATCH")
    more = dict(first={}, again=dict(draw=PLAN["again"]["draw"]), drawn=None)[kind]
    if more is None:
        import bodies
        more = dict(bodies.DESIGNS[PLAN["drawn"]["design"]])
    for k in z["run"][:PLAN["drawn"]["count"] if kind == "drawn" else None]:
        for a in both:
            yield dict(set=k[0], index=k[1], controller="camera", conditions=[*CONDITIONS, *(TURNED.values() if looks(a, task[tuple(k)][0]) else ())], contacts="all", **a, **more)


# --- reading ------------------------------------------------------------------------------------------
def checked(x, kind="first", entry=None, study=None):
    """Raises where a finished job can't stand in a count: another entry than that of its list, a run that is a study where none was asked for or the other way round, or an arm that looks without the whole check of its
    frames (score/looks.py): as many exposed as the controller was given, each with the true errors beside it. A run may end between the exposure of a frame and the step that hands it over.
    ``entry``, ``study``: what a list outside this file ran as, and whether its runs have to be studies."""
    from score import verdict
    p, bad = x["params"], lambda why: ValueError(f"{p['set']} {p['index']}: {why}. It is no score")
    entry, study = entry or ENTRY[kind], kind == "again" if study is None else study
    if x.get("entry") != entry:
        raise bad(f"ran as {x.get('entry')} and not as {entry}")
    for r in x["record"]["runs"]:
        m, name, task = r["metrics"], r["condition"]["name"], r["request"]["task"]
        sees, farther = looks(p, task), bool(control.chosen(p["planner"].get("nearer", False), task))
        if m.get("broke"):                          # the program stopped before it could write anything down. It counts as broken
            continue
        if verdict.study(r) != study:
            raise bad(f"{name} is {'no' if study else 'a'} study")
        if not (sees or farther):
            continue
        f, true = m.get("frames"), m.get("sight") or ()
        if not f or f.get("planned") != 1 + farther:
            raise bad(f"{name} looks and has no check of its frames")
        if sees and r["executed"] and ("exposed" not in f or f["given"] not in (len(f["exposed"]), len(f["exposed"]) - 1) or len(true) != len(f["exposed"])):
            raise bad(f"{name} has {len(f.get('exposed') or ())} frames exposed, {f.get('given')} given and {len(true)} with their true errors")


def rows(step, batch, kind="first"):
    """-> (base arm, arm with the step), each {(set, index, condition): row}. A job without a result is a broken row in every condition. Raises where the batch is not the list of the step."""
    from score import verdict
    from simq import store
    both = json.loads(json.dumps(arms(step)[1]))
    want = {json.dumps(p, sort_keys=True): p for p in map(lambda p: json.loads(json.dumps(p)), jobs(step, kind))}
    got = {json.dumps(x["params"], sort_keys=True): x for x in store.results(batch)}
    if got.keys() - want.keys():
        raise ValueError(f"{batch} has {len(got.keys() - want.keys())} jobs that are not in the list of {step}")
    if len({x["commit"] for x in got.values()}) > 1:
        raise ValueError(f"{batch} ran from more than one commit")
    if lack := want.keys() - got.keys():
        raise ValueError(f"{batch} is not finished: {len(lack)} of {len(want)} jobs have no result")
    out, sees = ({}, {}), any(len(p["conditions"]) > len(CONDITIONS) for p in want.values())
    for text, p in want.items():
        side, x, mine = out[p["planner"] == both[1]["planner"] and p["options"] == both[1]["options"]], got[text], {}
        if x["status"] != "done":               # after one retry, see trial7.gone
            mine = {c: dict(ok=side is out[0], press=None, refusal=None, broke=x["status"], cause="no result", path=None, task="?", familiar=None, nearer=False, lost=True) for c in p["conditions"]}
        else:
            checked(x, kind)
        for r in x["record"]["runs"] if not mine else ():
            m = r["metrics"]
            mine[r["condition"]["name"]] = dict(ok=bool(r["delivered_with_touch"]), press=verdict.press_N(r) if r["executed"] else 0., refusal=r["refusal"], broke=m.get("broke"), cause=r["cause"], path=[r["hashes"].get("path"), r["hashes"].get("final")],
                                                task=r["request"]["task"], familiar=r["request"]["familiar"], nearer=bool((m.get("nearer") or {}).get("on")), end_s=m.get("end_s"), where=((m.get("press") or {}).get("phase"), (m.get("press") or {}).get("thing")))
        if sees:
            for c, t in TURNED.items():
                mine.setdefault(t, dict(mine[c], copy=True))        # without a second look the run is the same under both cameras: python -m plant.same8 check turned
        side.update({(p["set"], p["index"], c): r for c, r in mine.items()})
    return out


def counts(a, b):
    """{condition: counts and names}, what the bar asks for, with the turned camera where an arm looks."""
    out = {}
    for c in [c for c in (*CONDITIONS, *TURNED.values()) if any(k[2] == c for k in b)]:
        keys = sorted(k for k in a.keys() & b.keys() if k[2] == c)
        out[c] = dict(of=len(keys), before=sum(a[k]["ok"] for k in keys), after=sum(b[k]["ok"] for k in keys), won=[k for k in keys if b[k]["ok"] and not a[k]["ok"]], lost=[k for k in keys if a[k]["ok"] and not b[k]["ok"]],
                      hard=[sum(hard(z[k]) for k in keys if not (a[k].get("lost") or b[k].get("lost"))) for z in (a, b)], new_hard=[k for k in keys if hard(b[k]) and not hard(a[k])], won_hard=[k for k in keys if hard(b[k]) and not a[k]["ok"]],
                      refused=[k for k in keys if b[k]["refusal"] and not a[k]["refusal"]], broke=[k for k in keys if b[k]["broke"] and not b[k].get("copy")], broke_before=[k for k in keys if a[k]["broke"] and not a[k].get("copy")])
    return out


def judge(step, n):
    """The bar of the plan, one line per part -> ("stays" | "out" | "not shown", [(good, text)], lost anywhere, [(good, text)] of what is read beside it and decides nothing)."""
    every = lambda k, where=CONDITIONS: sum(len(n[c][k]) for c in where)
    turned = lambda *where: [TURNED[c] for c in where if TURNED[c] in n]
    beside = lambda k, what, *where: f" (turned camera {every(k, turned(*where))}{what})" if turned(*where) else ""
    won, lost = every("won", MAIN), every("lost", MAIN)
    before, after = (sum(n[c]["hard"][i] for c in CONDITIONS) for i in (0, 1))
    tilt = " (turned camera {} to {})".format(*(sum(n[c]["hard"][i] for c in turned(*MAIN)) for i in (0, 1))) if turned(*MAIN) else ""
    pair = f" (turned camera {every('won', turned(*MAIN))} won, {every('lost', turned(*MAIN))} lost)" if turned(*MAIN) else ""
    old = after <= before, f"delivered runs above 10 N do not rise: {before} to {after}{tilt}"
    if STEPS[step].get("bar") == "press":
        lines = [(every("lost") == 0, f"no delivery lost in any condition: {every('lost')} lost, {every('won')} won{pair}"), (before > 0 and 3 * after <= 2 * before, f"delivered runs above 10 N fall by at least a third: {before} to {after}{tilt}")]
    else:
        lines = [(won > lost, f"wins more than it loses at mid and firstbuild together: {won} won, {lost} lost{pair}"), old]
    if STEPS[step].get("bar") == "refused":
        new, press = every("won"), every("won_hard")
        lines[1] = FIFTH * press <= new, f"of the runs newly delivered at most one in five press above 10 N: {press} of {new}{beside('won_hard', f' of ' + str(every('won', turned(*MAIN))), *MAIN)}"
    broke = sum(len(x["broke"]) for x in n.values())
    lines += [(not n["none"]["lost"], f"loses none at none: {len(n['none']['lost'])} lost"),
              (len(n["firstbuild-high"]["lost"]) <= len(n["firstbuild-high"]["won"]), f"at firstbuild-high not more lost than won: {len(n['firstbuild-high']['won'])} won, {len(n['firstbuild-high']['lost'])} lost"),
              (not every("refused"), f"no new refusal: {every('refused')} runs"), (not broke, f"no broken job or program: {broke} runs (without the step {sum(len(x['broke_before']) for x in n.values())})")]
    if STEPS[step].get("turned"):
        w, l = every("won", turned(*MAIN)), every("lost", turned(*MAIN))
        lines += [(w > l, f"with the turned camera it wins more than it loses at mid and firstbuild together: {w} won, {l} lost")]
    few = max(n[c]["of"] for c in CONDITIONS) < 3
    return "not shown" if few else "stays" if all(x for x, _ in lines) else "out", lines, sum(len(x["lost"]) for x in n.values()), [old] if STEPS[step].get("bar") == "refused" else []


def words(step):
    """The bar of a step, word for word."""
    b, s = PLAN["bar"], STEPS[step]
    return [b["text"], *([b[s["bar"]]] if "bar" in s else []), *([b["refused_says"]] if s.get("bar") == "refused" else []), *([b["turned"]] if s.get("turned") else [])]


def supposed(step):
    """What the two arms take for true without having seen it, as sentences. Those of the step alone are marked."""
    from score import controllers
    without, with_ = ({*controllers.assumes(dict(x["options"], planner=x["planner"]), "camera")} for x in arms(step)[1])
    return [f"{'(this step) ' if x not in without else ''}{x}" for x in sorted(with_, key=lambda x: (x in without, x))]


def table(n, name, a, b):
    """The counts by condition, those of the turned camera in the same line, and under it every request that changes by name."""
    for c in CONDITIONS:
        z, t = n[c], n.get(TURNED.get(c))
        print(f"{c}: with touch {z['before']} -> {z['after']} of {z['of']}" + (f" (turned camera {t['before']} -> {t['after']})" if t else "") + f", of these above 10 N {z['hard'][0]} -> {z['hard'][1]}" + (f" (turned {t['hard'][0]} -> {t['hard'][1]})" if t else ""))
        for z, camera in ((z, ""), (t, "turned camera, ")):
            for word, ks in (("won", z["won"]), ("lost", z["lost"]), ("newly above 10 N", z["new_hard"]), ("newly delivered and above 10 N", z["won_hard"]), ("newly refused", z["refused"]), ("broken", z["broke"]), ("broken without the step", z["broke_before"])) if z else ():
                if ks:
                    print(f"  {camera}{word}: " + ", ".join(name(k) + (f" ({b[k]['press']:.1f} N, {b[k]['where'][0]})" if "above" in word else f" ({b[k]['cause']})" if word == "lost" else f" ({a[k]['cause']})" if word == "won" else "") for k in ks))


def show(step, a, b, kind="first"):
    n, name = counts(a, b), lambda k: f"{b[k]['task'] if b[k]['task'] != '?' else a[k]['task']} {k[0]} {k[1]}"
    print(PLAN["said"])
    if any(k[2] in TURNED.values() for k in b):
        print(PLAN["beside"])
    print(PLAN["presses"])
    for x in supposed(step):
        print(f"ASSUMED: {x}")
    print(f"{step}, {dict(first='first list', again='other hidden errors of room and joints with the same mounting error and noise of the camera, a study', drawn='robot as drawn')[kind]}, on top of {', '.join(['candidate 7', *known(step)['base']])}: {len({k[:2] for k in b})} requests, "
          f"{sum(a[k]['path'] != b[k]['path'] for k in a.keys() & b.keys())} of {len(b)} runs end in another state than without the step")
    table(n, name, a, b)
    keys = sorted(a.keys() & b.keys())
    if drove := {k[:2] for k in keys if a[k]["nearer"] or b[k]["nearer"]}:
        rest = {k for k in keys if k[:2] not in drove}
        print(f"nearer acted on {len(drove)} requests. Without them, with touch: " + ", ".join(f"{c} {sum(a[k]['ok'] for k in rest if k[2] == c)} -> {sum(b[k]['ok'] for k in rest if k[2] == c)} of {sum(k[2] == c for k in rest)}" for c in n))
    for home in (True, False):
        some = [k for k in keys if b[k]["familiar"] is home and k[2] in MAIN]
        print(f"{'familiar' if home else 'unfamiliar'} rooms, mid and firstbuild: {sum(a[k]['ok'] for k in some)} -> {sum(b[k]['ok'] for k in some)} of {len(some)} runs")
    if limit := STEPS[step].get("name_above"):
        for side, z in (("without", a), ("with", b)):
            print(f"every run above {limit:g} N {side} the step: " + (", ".join(f"{name(k)} {k[2]} {z[k]['press']:.1f} N{'' if z[k]['ok'] else ' (not delivered)'}" for k in sorted(z) if (z[k]["press"] or 0.) > limit) or "-"))
    both = [k for k in keys if a[k]["ok"] and b[k]["ok"] and not a[k].get("lost") and not b[k].get("lost")]
    if both:
        print(f"where both deliver, {len(both)} runs, the step makes them {sum(b[k]['end_s'] - a[k]['end_s'] for k in both) / len(both):+.1f} s longer; longest run {max(b[k]['end_s'] for k in both):.0f} s")
    return n


def look(step, kind, batch, write=None):
    a, b = rows(step, batch, kind)
    n = show(step, a, b, kind)
    if write:
        z = known(step)
        if kind in z:
            raise ValueError(f"The list {kind} of {step} is written already")
        z[kind] = dict(batch=batch, requests=len({k[:2] for k in b}), other_state=sum(a[k]["path"] != b[k]["path"] for k in a.keys() & b.keys()), counts=numbers(n))
        save(step, z)


def note(step, *text):
    z = known(step)
    if not z or not text:
        raise ValueError("note STEP TEXT, for a step that has a file")
    save(step, dict(z, notes=[*z.get("notes", ()), " ".join(text)]))


def read(step, batch, write=None):
    if lack := gone(batch):
        raise ValueError(f"{len(lack)} jobs of {batch} have no result after one try: {', '.join(lack)}. First python -m simq retry {batch}. After the second try a lost job counts against the step")
    a, b = rows(step, batch)
    n = show(step, a, b)
    state, lines, lost, beside = judge(step, n)
    say, z = lambda some: [f"{'met' if good else 'MISSED'}: {text}" for good, text in some], known(step)
    print(f"it acts on {z['acts']} of {z['looked']} requests looked at")
    for x in words(step):
        print(f"THE BAR: {x}")
    print("\n".join(f"  {x}" for x in say(lines)))
    for x in say(beside):
        print(f"  by the old sentence of the bar, which decides nothing here, {x}")
    apart = dict(old_sentence=say(beside)) if beside else {}
    if broke := sorted(k for k in a if a[k]["broke"] and not a[k].get("copy")):
        second, others, *_ = judge(step, counts(as_if(a), b))
        apart.update(base_broke=[[*k, a[k]["broke"]] for k in broke], as_if_these_had_delivered=dict(state=second, bar=say(others)))
        print(f"broken without the step: {', '.join(f'{k[0]} {k[1]} {k[2]}' for k in broke)}. A job without a result after two tries counts as delivered above; once more as if the programs that broke had delivered too: {second.upper()}")
        print("\n".join(f"  {x}" for x in say(others)))
    print(f"{step}: {state.upper()}" + (f", fewer than 3 requests. It may stay only if nothing was lost: {lost} lost. The lead decides: python -m plant.trial8 keep {step} yes|no WHY" if state == "not shown" else ""))
    if write:
        if "state" in z:
            raise ValueError(f"The outcome of {step} is written already")
        z.update(batch=batch, state=state, counts=numbers(n), bar=say(lines), **apart)
        if state != "not shown":
            z["kept"] = state == "stays"
        elif lost:
            z["kept"] = False
        save(step, z)
    return state


def keep(step, answer, *why):
    if answer not in ("yes", "no") or not why:
        raise ValueError("keep STEP yes|no WHY")
    z = known(step)
    if z.get("run") == []:                      # planned, and it acts on nothing: there is no batch to read
        z["state"] = "not shown"
    if answer == "yes" and z.get("state") != "not shown":
        raise ValueError(f"{step} is {z.get('state') or 'not read'}. Only a step that was NOT SHOWN can be kept by a decision: one that misses its bar goes out")
    if answer == "yes" and any(x["lost"] for x in z.get("counts", {}).values()):
        raise ValueError(f"{step} was not shown and lost something: it goes out")
    unused.OUT.mkdir(parents=True, exist_ok=True)
    save(step, dict(z or dict(step=step, state="not tried"), kept=answer == "yes", decided=" ".join(why)))


def state():
    for k in STEPS:
        z = known(k)
        print(f"{k:7s}", z.get("state") or ("chosen, not read" if z else "not tried"), *([f"acts on {z['acts']} of {z['looked']}"] if "acts" in z else []), *([f"kept: {z['kept']}"] if "kept" in z else []), z.get("decided", ""))
    print(f"base arm of the next step: {', '.join(['candidate 7', *kept()])}\n{json.dumps(arm(kept()))}")


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    lists = dict(order=lambda step: map(list, pool(step)), plans=planning, jobs=jobs, again=lambda step: jobs(step, "again"), drawn=lambda step: jobs(step, "drawn"))
    if what in lists:
        for job in lists[what](*given):
            print(json.dumps(job))
    elif what in ("choose", "read", "look", "note", "keep", "state"):
        dict(choose=choose, read=read, look=look, note=note, keep=keep, state=state)[what](*given)
    else:
        print(__doc__)
