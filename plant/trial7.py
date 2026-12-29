"""One tool for every trial of round 7: draw, plan both arms, keep what the step changes, write the lists, read them against the bar. Development only, everything simulated.

    python -m plant.trial7 order STEP             the requests that the step may look at, in the order of the rule
    python -m plant.trial7 plans STEP [N [M]]     planning alone, both arms, from the N-th to the M-th of them (default: as many as the plan says). Entry plant.trial7:plans, --timeout 7200
    python -m plant.trial7 choose STEP BATCH ...  reads these plans and writes plant/jobs/r7/STEP.json: on how many of how many the step acts, and which are run. COMMIT IT before the next line
    python -m plant.trial7 jobs STEP              both arms on these requests, four conditions. Entry score.run:one, --timeout 7200. One batch, one commit
    python -m plant.trial7 again STEP             the same requests with other hidden errors. Entry study10.again:one
    python -m plant.trial7 drawn STEP             the first 5 on the robot as drawn. Entry bodies.trial:one
    python -m plant.trial7 read STEP BATCH [write]     won, lost, presses, refusals and broken jobs by condition and by name, and the bar. write: puts the outcome into plant/jobs/r7/STEP.json
    python -m plant.trial7 look STEP again|drawn BATCH [write]      the same for these two lists, without a bar. write: puts the counts into plant/jobs/r7/STEP.json, beside the outcome
    python -m plant.trial7 note STEP TEXT         one more sentence for plant/jobs/r7/STEP.json: why a request was lost
    python -m plant.trial7 keep STEP yes|no WHY   for a step that was NOT SHOWN or that the lead decides
    python -m plant.trial7 state                  every step, and what the base arm of the next one has
    python -m plant.trial7 returns                the detector of the step beside on 300 further rooms. Entry plant.trial7:returns

The questions, the requests, the bar, the expectations and the order stand in plant/plan7.json. THE RULE: a step takes the requests of its tasks from the fresh block fresh7 (score/sets.py) and, where the plan
says "homes", from the public sets homesthree (from 60), homesfour and homesfive without those in plant/jobs/used-g7-29dec.json (plant.unseen.used() on 29 December 2026, before the first draw of this round),
drops what another step of this round has run, and orders the rest by sha256("round7|STEP|SET|INDEX"). Both arms are planned. The step acts on a request when the program, the places where the hands feel, or the
refusal differ, or where the plan says "always", because there the settings of the controller differ on every request that has a program. The first 20 on which it acts are run, whatever happens to them.

Base arm: the candidate of round 6 (plant/candidate6.py, camera, options of plant/candidate.py) with all steps that have stayed so far. A step whose "needs" have not stayed is not tried.
"""
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace

from . import candidate, candidate6, unseen

HERE = Path(__file__).resolve().parent
PLAN = json.loads((HERE / "plan7.json").read_text())
STEPS, CONDITIONS = PLAN["steps"], PLAN["conditions"]
USED, OUT = HERE / "jobs/used-g7-29dec.json", HERE / "jobs/r7"
EACH = 4            # requests in one job that plans
MAIN = "mid", "firstbuild"


# --- what an arm is ---------------------------------------------------------------------------------
def merged(a, b):
    """``b`` on top of ``a``: a switch that is only on takes settings, and settings add up."""
    out = dict(a)
    for k, v in b.items():
        out[k] = merged(out[k], v) if isinstance(out.get(k), dict) and isinstance(v, dict) else v
    return out


def arm(names):
    """The two halves of a job of score.run:one, for round 6 with these steps."""
    out = dict(options=candidate.OPTIONS, planner=candidate6.PLANNER["camera"])
    for name in STEPS:
        if name in names:
            out = merged(out, {k: STEPS[name][k] for k in out})
    return out


def file(step):
    return OUT / f"{step}.json"


def known(step):
    return json.loads(file(step).read_text()) if file(step).exists() else {}


def kept():
    """The steps that have stayed, by their files."""
    return [k for k in STEPS if known(k).get("kept")]


def arms(step):
    """(base arm, base arm with the step). Once a step has been chosen for, its base stays what it was then."""
    base = known(step).get("base")
    if base is None:
        base = kept()
        if lack := [k for k in STEPS[step]["needs"] if k not in base]:
            raise ValueError(f"{step} is only tried on top of {', '.join(lack)}, which has not stayed")
        if wait := [k for k in STEPS[step]["after"] if "kept" not in known(k)]:
            raise ValueError(f"{step} waits for {', '.join(wait)}")
    return base, (arm(base), arm([*base, step]))


# --- which requests ---------------------------------------------------------------------------------
def pool(step):
    """[(set, index)] that the step may look at, in the order of the rule."""
    from fable import g7
    from score import sets
    gone = {tuple(x) for k in STEPS if k != step for x in known(k).get("run", ())}
    used, found = json.loads(USED.read_text()), []
    for f in STEPS[step]["from"]:
        if f["set"] == "homes":
            some = [(name, r["index"], r["task"], r["cell"]) for name in unseen.SETS for r in g7.requests(blocks=[sets.G7.index(name)]) if r["index"] >= unseen.FROM.get(name, 0) and r["index"] not in used[name]]
        else:
            some = [(f["set"], i, c["task"], c["cell"]) for i, c in enumerate(sets.read(f["set"])["cases"])]
        found += [(name, i) for name, i, task, cell in some if task in f["tasks"] and (f["cells"] == "any" or cell not in sets.FAMILIAR)]
    return sorted((k for k in found if k not in gone), key=lambda k: hashlib.sha256(f"round7|{step}|{k[0]}|{k[1]}".encode()).hexdigest())


def planning(step, first=0, last=None):
    s, (base, (a, b)) = STEPS[step], arms(step)
    these = pool(step)[int(first):int(last) if last else s.get("look")]
    for k in range(0, len(these), EACH):
        yield dict(step=step, base=base, first=int(first) + k, requests=these[k:k + EACH], arms=[a, b], **{k: True for k in ("always", "sees", "refused") if s.get(k)})


def place(prog, settings):
    """Where control/feel.py would touch beside a dish. For all other articles the program decides that alone."""
    from control import feel
    from score.run import sha
    if prog.c["room"]["item"] not in ("bowl", "plate") or len(next(s.grip for s in prog.segments if s.name == "Grip")) < 2:
        return None
    part = feel.Feel(SimpleNamespace(prog=prog, arms="ab", log={}), feel.Settings(**settings))
    return dict(way=sha(part.probe) if part.probe else None, why=part.why, checks=part.checks, far=bool((part.probe or {}).get("far")), up="up" in (part.probe or {}))


def summary(plan, options):
    from score.run import sha
    p = plan.prog
    edge = plan.info.get("edge") or {}
    out = dict(refusal=plan.refusal, path=sha(p.recipe()) if p is not None else None, effort=p and float(p.effort), notes=sha(p.notes) if p is not None else None,
               feels=place(p, options["feel"]) if p is not None else None, edge=edge.get("places") if edge.get("on") else None)
    return dict(out, said={k: (p.notes if p is not None else {}).get(k) for k in ("grasp", "holds", "think_s", "last")})


def differs(a, b, always=False):
    """Why the step acts on a request: names of what is not the same. Empty where both arms do the same."""
    if a["refusal"] and b["refusal"]:
        return []
    out = [k for k in ("refusal", "path", "effort", "notes", "feels", "edge") if a[k] != b[k]]
    return out or ["settings"] * bool(always)


def plans(p):
    """Entry for the queue. Plans the requests of a job as score.run does, both arms from one picture. Nothing is simulated, and no error is drawn but the noise of the camera."""
    import time
    from unittest import mock
    import bodies
    from score import conditions, controllers, sets
    out = []
    only = lambda case, room, *more, **on: controllers.Plan(refusal="stop", believed=room)      # the estimate alone
    with bodies.using("outboard155"):
        for name, index in p["requests"]:
            q, t = sets.request(name, index), time.process_time()
            case = dict(controllers.brief(q, bodies.settings("outboard155", "broad"), 0), camera_mount=controllers.MOUNT)
            shot = controllers.picture(case, q["room"], conditions.hidden(sets.salt(name), q, "camera"))
            first, second = p["arms"]
            row = dict(set=name, index=index, task=q["task"], cell=q["cell"], familiar=q["familiar"])
            if p.get("sees"):
                with mock.patch.object(controllers, "_plan", only):
                    rooms = [controllers.camera(case, *shot, **x["planner"]).believed for x in p["arms"]]
                if rooms[0] == rooms[1]:
                    out.append(dict(row, acts=[], same_estimate=True, cpu_s=round(time.process_time() - t, 1)))
                    continue
            before = controllers.camera(case, *shot, **first["planner"])
            a = summary(before, first["options"])
            if p.get("refused") and before.prog is not None:           # the planners of this step are asked only where there is no plan
                b = a
            elif first["planner"] == second["planner"]:
                b = summary(before, second["options"])
            else:
                b = summary(controllers.camera(case, *shot, **second["planner"]), second["options"])
            out.append(dict(row, a=a, b=b, acts=differs(a, b, p.get("always")), cpu_s=round(time.process_time() - t, 1)))
    return dict(plans=out)


def choose(step, *batches):
    """Fixes which requests are run, before any of them is."""
    from simq import store
    if file(step).exists():
        raise ValueError(f"{file(step).name} is there already: a step gets one draw")
    order, rows, broken, base = pool(step), {}, [], None
    for name in batches:
        for x in store.results(name):
            p = x["params"]
            base = p["base"] if base is None else base              # what had stayed when the planning was asked for. Another step may have been read since
            if p["step"] != step or p["base"] != base or p["arms"] != json.loads(json.dumps([arm(base), arm([*base, step])])):
                raise ValueError(f"{name} planned another step or other arms")
            broken += [(name, x["params"]["requests"], x["status"])] * (x["status"] != "done")
            rows.update({(r["set"], r["index"]): r for r in (x.get("record") or {}).get("plans", ())})
    if broken:
        raise ValueError(f"Planning broke: {broken}")
    looked, run = [], []
    for k in order:
        if k not in rows or len(run) == PLAN["most"]:
            break
        looked.append(k)
        run += [k] * bool(rows[k]["acts"])
    whole = len(run) == PLAN["most"] or len(looked) == len(order)
    if not whole:
        raise ValueError(f"{len(run)} of {len(looked)} looked at so far, {len(order)} may be: python -m plant.trial7 plans {step} {len(looked)} {len(order)}")
    why = Counter(w for k in run for w in rows[k]["acts"])
    z = dict(step=step, base=base, plans=list(batches), looked=len(looked), could=len(order), acts=len(run), refused={n: sum(bool((rows[k].get(n) or {}).get("refusal")) for k in looked) for n in "ab"},
             why=dict(why), tasks=dict(Counter(rows[k]["task"] for k in run)), familiar=sum(rows[k]["familiar"] for k in run), run=run)
    OUT.mkdir(parents=True, exist_ok=True)
    save(step, z)
    print(f"{step}, on top of {', '.join(base) or 'round 6'}: it acts on {len(run)} of {len(looked)} requests looked at ({len(order)} could be), {z['tasks']}, {z['familiar']} in familiar rooms; what differs: {z['why']}")


def save(step, z):
    file(step).write_text("{\n" + ",\n".join(f" {json.dumps(k)}: {json.dumps(v)}" for k, v in z.items()) + "\n}\n")


# --- lists --------------------------------------------------------------------------------------------
def jobs(step, kind="first"):
    z, (_, both) = known(step), arms(step)
    if not z:
        raise ValueError(f"First: python -m plant.trial7 choose {step} BATCH")
    more = dict(first={}, again=dict(draw=PLAN["again"]["draw"]), drawn=None)[kind]
    if more is None:
        import bodies
        more = dict(bodies.DESIGNS[PLAN["drawn"]["design"]])
    for name, index in z["run"][:PLAN["drawn"]["count"] if kind == "drawn" else None]:
        for a in both:
            yield dict(set=name, index=index, controller="camera", conditions=CONDITIONS, contacts="all", **a, **more)


# --- reading ------------------------------------------------------------------------------------------
def rows(step, batch, kind="first"):
    """-> (base arm, arm with the step), each {(set, index, condition): row}. A job without a result is a broken row in every condition. Raises where the batch is not the list of the step."""
    from score import verdict
    from simq import store
    _, both = arms(step)
    want = {json.dumps(p, sort_keys=True): p for p in map(lambda p: json.loads(json.dumps(p)), jobs(step, kind))}
    got = {json.dumps(x["params"], sort_keys=True): x for x in store.results(batch)}
    if got.keys() - want.keys():
        raise ValueError(f"{batch} has {len(got.keys() - want.keys())} jobs that are not in the list of {step}")
    if len({x["commit"] for x in got.values()}) > 1:
        raise ValueError(f"{batch} ran from more than one commit")
    if lack := want.keys() - got.keys():
        raise ValueError(f"{batch} is not finished: {len(lack)} of {len(want)} jobs have no result")
    out = {}, {}
    for text, p in want.items():
        side = out[p["planner"] == both[1]["planner"] and p["options"] == both[1]["options"]]
        x = got[text]
        if x["status"] != "done":               # after one retry, see gone(). It counts against the step: not delivered if it is the step's, delivered if it belongs to the base (the lead's rule for claims)
            side.update({(p["set"], p["index"], c): dict(ok=side is out[0], press=None, refusal=None, broke=x["status"], cause="no result", path=None, task="?", familiar=None, lost=True) for c in CONDITIONS})
            continue
        for r in x["record"]["runs"]:
            m = r["metrics"]
            side[p["set"], p["index"], r["condition"]["name"]] = dict(ok=bool(r["delivered_with_touch"]), press=verdict.press_N(r) if r["executed"] else 0., refusal=r["refusal"], broke=m.get("broke"), cause=r["cause"],
                                                                      path=[r["hashes"].get("path"), r["hashes"].get("final")], task=r["request"]["task"], familiar=r["request"]["familiar"], end_s=m.get("end_s"),
                                                                      where=((m.get("press") or {}).get("phase"), (m.get("press") or {}).get("thing")))
    return out


def gone(batch):
    """Jobs without a result that have had one try only. Nothing is judged before the second."""
    from simq import store
    return [f"{x['params']['set']} {x['params']['index']}" for x in store.results(batch) if x["status"] != "done" and x.get("attempt", 1) < 2]


def as_if(a):
    """The base arm as if every program of it that broke inside a finished job had delivered."""
    return {k: dict(r, ok=True) if r["broke"] and not r["ok"] else r for k, r in a.items()}


def hard(r):
    from score import verdict
    return r["ok"] and (r["press"] or 0.) > verdict.PRESS_N


def counts(a, b):
    """{condition: counts and names}, what the bar asks for. What pressed in a job without a result nobody knows, so such a pair is in neither sum of the presses."""
    out = {}
    for c in CONDITIONS:
        keys = sorted(k for k in a.keys() & b.keys() if k[2] == c)
        out[c] = dict(of=len(keys), before=sum(a[k]["ok"] for k in keys), after=sum(b[k]["ok"] for k in keys), won=[k for k in keys if b[k]["ok"] and not a[k]["ok"]], lost=[k for k in keys if a[k]["ok"] and not b[k]["ok"]],
                      hard=[sum(hard(z[k]) for k in keys if not (a[k].get("lost") or b[k].get("lost"))) for z in (a, b)], new_hard=[k for k in keys if hard(b[k]) and not hard(a[k])], hard_from_refused=[k for k in keys if hard(b[k]) and a[k]["refusal"]],
                      refused=[k for k in keys if b[k]["refusal"] and not a[k]["refusal"]], broke=[k for k in keys if b[k]["broke"]], broke_before=[k for k in keys if a[k]["broke"]])
    return out


def judge(step, n):
    """The bar of the plan, one line per part -> ("stays" | "out" | "not shown", [(good, text)], lost anywhere)."""
    won, lost = (sum(len(n[c][k]) for c in MAIN) for k in ("won", "lost"))
    every = lambda k: sum(len(n[c][k]) for c in CONDITIONS)
    before, after = (sum(n[c]["hard"][i] for c in CONDITIONS) for i in (0, 1))
    if STEPS[step].get("bar") == "press":
        lines = [(every("lost") == 0, f"no delivery lost in any condition: {every('lost')} lost, {every('won')} won"), (before > 0 and 3 * after <= 2 * before, f"delivered runs above 10 N fall by at least a third: {before} to {after}")]
    else:
        lines = [(won > lost, f"wins more than it loses at mid and firstbuild together: {won} won, {lost} lost"), (after <= before, f"delivered runs above 10 N do not rise: {before} to {after}")]
    lines += [(not n["none"]["lost"], f"loses none at none: {len(n['none']['lost'])} lost"),
              (len(n["firstbuild-high"]["lost"]) <= len(n["firstbuild-high"]["won"]), f"at firstbuild-high not more lost than won: {len(n['firstbuild-high']['won'])} won, {len(n['firstbuild-high']['lost'])} lost"),
              (not every("refused"), f"no new refusal: {every('refused')} runs"), (not every("broke"), f"no broken job or program: {every('broke')} runs (without the step {every('broke_before')})")]
    few = max(n[c]["of"] for c in CONDITIONS) < 3
    good = all(x for x, _ in lines)
    return "not shown" if few else "stays" if good else "out", lines, every("lost")


def supposed(step):
    """What the two arms take for true without having seen it, as sentences. Those of the step alone are marked."""
    from score import controllers
    without, with_ = ({*controllers.assumes(dict(x["options"], planner=x["planner"]), "camera")} for x in arms(step)[1])
    return [f"{'(this step) ' if x not in without else ''}{x}" for x in sorted(with_, key=lambda x: (x in without, x))]


def show(step, a, b, kind="first"):
    n, name = counts(a, b), lambda k: f"{b[k]['task'] if b[k]['task'] != '?' else a[k]['task']} {k[0]} {k[1]}"
    print(PLAN["said"])
    for x in supposed(step):
        print(f"ASSUMED: {x}")
    print(f"{step}, {dict(first='first list', again='other hidden errors, a study', drawn='robot as drawn')[kind]}, on top of {', '.join(known(step)['base']) or 'round 6'}: {len({k[:2] for k in b})} requests, "
          f"{sum(a[k]['path'] != b[k]['path'] for k in a.keys() & b.keys())} of {len(b)} runs end in another state than without the step")
    for c, z in n.items():
        print(f"{c}: with touch {z['before']} -> {z['after']} of {z['of']}, of these above 10 N {z['hard'][0]} -> {z['hard'][1]}")
        for word, ks in (("won", z["won"]), ("lost", z["lost"]), ("newly above 10 N", z["new_hard"]), ("  of these without a plan before", z["hard_from_refused"]), ("newly refused", z["refused"]), ("broken", z["broke"]), ("broken without the step", z["broke_before"])):
            if ks:
                print(f"  {word}: " + ", ".join(name(k) + (f" ({b[k]['cause']})" if word == "lost" else f" ({b[k]['press']:.1f} N, {b[k]['where'][0]})" if "above" in word or "of these" in word else f" ({a[k]['cause']})" if word == "won" else "") for k in ks))
    for home in (True, False):
        some = [k for k in a.keys() & b.keys() if b[k]["familiar"] is home and k[2] in MAIN]
        print(f"{'familiar' if home else 'unfamiliar'} rooms, mid and firstbuild: {sum(a[k]['ok'] for k in some)} -> {sum(b[k]['ok'] for k in some)} of {len(some)} runs")
    if limit := STEPS[step].get("name_above"):
        for side, z in (("without", a), ("with", b)):
            print(f"every run above {limit:g} N {side} the step: " + (", ".join(f"{name(k)} {k[2]} {z[k]['press']:.1f} N{'' if z[k]['ok'] else ' (not delivered)'}" for k in sorted(z) if (z[k]["press"] or 0.) > limit) or "-"))
    other = {k[:2] for k in a.keys() & b.keys() if a[k]["ok"] != b[k]["ok"] or hard(a[k]) != hard(b[k])}
    print(f"delivery or press above 10 N changes in some condition on {len(other)} of {len({k[:2] for k in b})} requests")
    both = [k for k in a.keys() & b.keys() if a[k]["ok"] and b[k]["ok"] and not a[k].get("lost") and not b[k].get("lost")]
    if both:
        print(f"where both deliver, {len(both)} runs, the step makes them {sum(b[k]['end_s'] - a[k]['end_s'] for k in both) / len(both):+.1f} s longer; longest run {max(b[k]['end_s'] for k in both):.0f} s")
    return n


def numbers(n):
    """What stays of the counts in the file of a step."""
    return {c: dict(of=x["of"], before=x["before"], after=x["after"], above_10N=x["hard"], won=[k[:2] for k in x["won"]], lost=[k[:2] for k in x["lost"]]) for c, x in n.items()}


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
    state, lines, lost = judge(step, n)
    z = known(step)
    print(f"it acts on {z['acts']} of {z['looked']} requests looked at")
    for good, text in lines:
        print(f"  {'met   ' if good else 'MISSED'} {text}")
    apart = {}
    if broke := sorted(k for k in a if a[k]["broke"]):
        second, others, _ = judge(step, counts(as_if(a), b))
        apart = dict(base_broke=[[*k, a[k]["broke"]] for k in broke], as_if_these_had_delivered=dict(state=second, bar=[f"{'met' if good else 'MISSED'}: {text}" for good, text in others]))
        print(f"broken without the step: {', '.join(f'{k[0]} {k[1]} {k[2]}' for k in broke)}. A job without a result after two tries counts as delivered above; once more as if the programs that broke had delivered too: {second.upper()}")
        for good, text in others:
            print(f"  {'met   ' if good else 'MISSED'} {text}")
    print(f"{step}: {state.upper()}" + (f", fewer than 3 requests. It may stay only if nothing was lost: {lost} lost. The lead decides: python -m plant.trial7 keep {step} yes|no WHY" if state == "not shown" else ""))
    if write:
        if "state" in z:
            raise ValueError(f"The outcome of {step} is written already")
        z.update(batch=batch, state=state, counts=numbers(n),
                 bar=[f"{'met' if good else 'MISSED'}: {text}" for good, text in lines], **apart)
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
    if answer == "yes" and z.get("state") == "out":
        raise ValueError(f"{step} missed its bar, and a step that misses goes out")
    if answer == "yes" and any(x["lost"] for x in z.get("counts", {}).values()) and z.get("state") == "not shown":
        raise ValueError(f"{step} was not shown and lost something: it goes out")
    OUT.mkdir(parents=True, exist_ok=True)
    save(step, dict(z or dict(step=step, state="not tried"), kept=answer == "yes", decided=" ".join(why)))


def state():
    for k in STEPS:
        z = known(k)
        print(f"{k:7s}", z.get("state") or ("chosen, not read" if z else "not tried"), *([f"acts on {z['acts']} of {z['looked']}"] if "acts" in z else []), *([f"kept: {z['kept']}"] if "kept" in z else []), z.get("decided", ""))
    print(f"base arm of the next step: round 6 with {', '.join(kept()) or 'nothing more'}\n{json.dumps(arm(kept()))}")


# --- the detector of the step beside ------------------------------------------------------------------
def rooms():
    """[(task, cell, seed)] by the rule in the plan."""
    from robot.home_layout import FULL
    tasks = [t for t in FULL if t not in ("shelf", "drawer", "cupboard")]
    cells = "room", "both", "same", "both", "room", "item"
    return [(tasks[n % len(tasks)], cells[n // len(tasks) % len(cells)], PLAN["detector"]["origin"] + n) for n in range(PLAN["detector"]["rooms"])]


def detecting(each=25):
    every = rooms()
    for k in range(0, len(every), each):
        yield dict(rooms=every[k:k + each])


def returns(p):
    """Entry for the queue. What the switch beside finds of the side returns, against the true room. No plan is made."""
    import bodies
    from fable import sight
    from control import see
    from robot import side_view
    from robot.depth_pose import Unseen
    from score import conditions, controllers, sets
    out = []
    with bodies.using("outboard155"):
        for task, cell, seed in p["rooms"]:
            q = dict(sets.case(task, cell, seed), set="returns", index=seed - PLAN["detector"]["origin"])
            case, row = dict(controllers.brief(q, bodies.settings("outboard155", "broad"), 0), camera_mount=controllers.MOUNT), dict(task=task, cell=cell, seed=seed)
            shot = controllers.picture(case, q["room"], conditions.hidden("round7|returns", q, "camera"))
            try:
                room, _ = sight.estimate(task, *shot, sides=True)
            except Unseen:
                out.append(dict(row, seen=False))
                continue
            new, _ = see.more(room, [shot], ["beside"])
            out.append(dict(row, seen=True, **{k: side_view.score(q["room"], z) for k, z in (("before", room), ("after", new))}))
    return dict(returns=out)


def detector(batch, far_mm=10.):
    from simq import store
    got = [r for x in store.results(batch) if x["status"] == "done" for r in x["record"]["returns"]]
    seen_ = [r for r in got if r["seen"]]
    faces = lambda r, k: {f["sign"]: f for f in r[k]["faces"] if f["found"]}
    fresh = [(r, f) for r in seen_ for s, f in faces(r, "after").items() if s not in faces(r, "before")]
    wrong = [r["seed"] for r in seen_ if r["after"]["false"] > r["before"]["false"]] + [r["seed"] for r, f in fresh if abs(f["error_y_mm"]) > far_mm]
    missed = sum(not f["found"] for r in seen_ for f in r["before"]["faces"])
    worst = lambda k: max((abs(f[k]) for _, f in fresh), default=0.)
    print(f"simulated, {len(got)} of {PLAN['detector']['rooms']} rooms, {len(seen_)} seen by the estimate: {missed} side returns missed without beside, {len(fresh)} of them found with it, their face off sideways by at most "
          f"{worst('error_y_mm'):.1f} mm; false: {len(wrong)} {wrong or ''} (0 allowed). Only the sideways place is judged. What the picture shows of them begins up to {worst('error_x_mm'):.0f} mm beside the true front end "
          f"and ends up to {worst('error_top_mm'):.0f} mm beside the true top, and the block that the planner keeps clear of leaves out at most {worst('unmodeled_mm'):.1f} mm of the true return")


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    lists = dict(order=lambda step: map(list, pool(step)), plans=planning, jobs=jobs, again=lambda step: jobs(step, "again"), drawn=lambda step: jobs(step, "drawn"), returns=detecting)
    if what in lists:
        for job in lists[what](*given):
            print(json.dumps(job))
    elif what in ("choose", "read", "look", "note", "keep", "state", "detector"):
        dict(choose=choose, read=read, look=look, note=note, keep=keep, state=state, detector=detector)[what](*given)
    else:
        print(__doc__)
