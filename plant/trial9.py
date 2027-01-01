"""The one trial of the second form of sight, round 9: draw, plan, lists, reader. Development only, everything simulated.

    python -m plant.trial9 same simple|drawn|more bar D: 9, 4 and 2 jobs of candidate 8 as it stands whose runs are stored (THE RULE FOR BAR D below). Entry score.run:one for simple, bodies.trial:one for the two others
    python -m plant.trial9 check SIMPLE DRAWN MORE OFF [write]      these three lists, and OFF, the 8 jobs of python -m plant.same8 jobs off 8 (round 6 with everything off, four hand-overs), against the stored runs, field by field.
                                                  write: plant/jobs/r9/before.json
    python -m plant.trial9 traced TEXT            who has traced the inputs of the second form, and what came out. Beside bar D in that file. Only then a fresh request may be planned
    python -m plant.trial9 order STEP             the requests that may be drawn, in the order of the rule. Names only
    python -m plant.trial9 plans STEP EACH WHOLE [BATCH ...]   planning alone, for both robots: the first EACH of every task and the first WHOLE of all, without those that the lists BATCH have planned. Entry plant.trial9:plans
    python -m plant.trial9 choose STEP BATCH ...  walks the rule through these plans and writes plant/jobs/r9/STEP.json. It says what has to be planned first where a plan is missing. COMMIT IT before the next line
    python -m plant.trial9 jobs STEP              the list: 200 jobs. Entry plant.trial9:one, --timeout 7200. One batch, one commit
    python -m plant.trial9 read STEP BATCH [write]     every bar, once, when all jobs are done. write: puts the outcome into plant/jobs/r9/STEP.json
    python -m plant.trial9 note STEP TEXT         one more sentence for that file
    python -m plant.trial9 say                    what stands beside every number, the bars word for word and the expectation

THE OUTCOME, read once on 31 December 2026: OUT. A and A2 are met, B is missed by one run and C by four (plant/jobs/r9/second.json, with every request won and lost). plant/aside9.py has what was run beside it, without a bar.

STEP is second, the trial, or rehearsal: the same tool from end to end on 4 USED requests, whose bars decide nothing. Form, settings, rule, bars, reading and expectation stand in plant/plan9.json, committed before any
fresh request was planned. Lists go in with --track pkg3 --priority 25 --timeout 7200.

THE RULE FOR BAR D, written before any of its jobs ran. Candidate 8 as it stands, every condition that is stored. Order sha256("round9|same|SET|INDEX").
simple    of r8-sight the two hand-overs fresh7 313 and homesfive 101 and the first two of two other tasks, no bins, whose steps that list had not. Its arm lacks what acts on bins, so the options are left aside there. Of p3r-joint
          the hand-over fresh7 338, the first bin, the first shelf and the first of another task. And fresh7 325, a hand-over of r8-nearer, in the words of that list: without the switch nearer it has no plan. 9 jobs
drawn     of p3r-drawn the first two hand-overs and the first two of two other tasks. 4 jobs
Six hand-overs in all. The files of the queue are asked for names and tasks alone before the comparison.
more      written after the first two lists were read: every run of them was equal, but the shelf fresh7 268, the spoon fresh7 341 and the hand-over fresh7 325 have no plan, so nothing moved there and little was compared. So of
          p3r-drawn the first shelf that has a program in the stored list (p3r-joint has none), and of p3r-joint the first request with one that is no hand-over, no bin and not in simple. 2 jobs, from the commit of the others.
          Only hand-overs that moved count.
"""
from collections import Counter, defaultdict
import hashlib
import json
import math
from pathlib import Path
import sys
from unittest.mock import patch

import bodies
import control

from . import candidate7, candidate8, same7, same8, trial8, unused
from .trial7 import hard, merged

PLAN = json.loads((Path(__file__).resolve().parent / "plan9.json").read_text())
STEP = "second"
TASKS, TURNED = PLAN["tasks"], (*trial8.TURNED.values(),)
ROBOTS = dict(drawn=bodies.DESIGNS["drawn"], simple={})
ARMS = dict(r7=candidate7.ARMS["r7"], r8=candidate8.ARMS["r8"], second=merged(candidate8.ARMS["r8"], dict(options=dict(sight=dict(second=True)))))
SAYS = dict(r7="candidate 7", r8="candidate 8", second="the new form")
ENTRY = dict(drawn="bodies.trial:one", simple="score.run:one")          # behind plant.trial9:one, which puts study18.record round the arms that look
EACH = 4                    # requests in one job that plans
WRONG, FAR, LIMITS = 4., 8., (3., 4., 5., 6., 8.)       # mm
MORE = 2                    # delivered runs above 10 N that the new form may have more
HANDOVERS = 4               # at least, among what bar D compares
OFF = 8                     # jobs of python -m plant.same8 jobs off
BATCHES = "r8-sight", "p3r-joint", "p3r-drawn", "r8-nearer"


def text(p):
    return json.dumps(json.loads(json.dumps(p)), sort_keys=True)


def plain(p):
    return json.loads(json.dumps(p))


# --- files of the trial ---------------------------------------------------------------------------------
def file(step):
    return unused.NEXT / f"{step}.json"


def known(step):
    return json.loads(file(step).read_text()) if file(step).exists() else {}


def save(step, z):
    file(step).parent.mkdir(parents=True, exist_ok=True)
    file(step).write_text("{\n" + ",\n".join(f" {json.dumps(k)}: {json.dumps(v)}" for k, v in z.items()) + "\n}\n")


# --- which requests -------------------------------------------------------------------------------------
def pool(step):
    """{(set, index): task} that may be drawn, in the order of the rule."""
    if step not in PLAN["draw"]:
        raise ValueError(f"STEP is one of {', '.join(PLAN['draw'])}")
    names = unused.left(but=STEP, before=10) if step == STEP else {tuple(k) for k in candidate8.noted()["joint"]["run"]}
    task = {k: unused.pool()[k][0] for k in names}
    return {k: task[k] for k in sorted(task, key=lambda k: hashlib.sha256(f"round9|{step}|{k[0]}|{k[1]}".encode()).hexdigest()) if task[k] in TASKS}


def shut(step):
    """Raises where a fresh request must not be planned yet (PLAN, before)."""
    from score import verdict
    if any(verdict.study(dict(options=dict(x["options"], planner=x["planner"]))) for x in ARMS.values()):
        raise ValueError("An option of an arm is still a study (score/verdict.py)")
    if step == STEP and not (known("before").get("met") and known("before").get("traced")):
        raise ValueError(f"{'Bar D is not written down as met' if not known('before').get('met') else 'Nobody has traced the inputs yet'}. {PLAN['before']}")


def planning(step, each, whole, *batches):
    shut(step)
    every, have, seen, some = pool(step), planned(step, batches)[0], Counter(), []
    for n, (k, task) in enumerate(every.items()):
        seen[task] += 1
        some += [k] * ((seen[task] <= int(each) or n < int(whole)) and k not in have)
    for n in range(0, len(some), EACH):
        yield dict(step=step, requests=some[n:n + EACH], arm=ARMS["r8"], robots=ROBOTS)


def plans(p):
    """Entry for the queue. Plans the requests of a job as score.run does, for each robot from its own picture. Nothing is simulated, and no error is drawn but those of the camera."""
    import time
    from score import conditions, controllers, run, sets
    out = []
    for name, index in p["requests"]:
        q, t = sets.request(name, index), time.process_time()
        z = dict(set=name, index=index, task=q["task"], cell=q["cell"], familiar=q["familiar"], robots={})
        for robot, made in p["robots"].items():
            body, hand, wrist = made.get("body", "outboard155"), made.get("hand", "broad"), made.get("wrist", {})
            with bodies.using(body, hand), run._wrist(wrist):
                case = dict(controllers.brief(q, bodies.settings(body, hand, wrist.get("mass") if wrist.get("plan") else None), 0), camera_mount=controllers.MOUNT)
                there = dict(case, wrist_case=wrist["mass"]) if wrist.get("mass") else case
                plan = controllers.camera(case, *controllers.picture(there, q["room"], conditions.hidden(sets.salt(name), q, "camera")), **p["arm"]["planner"])
            z["robots"][robot] = dict(refusal=plan.refusal, **({} if plan.prog is None else dict(path=run.sha(plan.prog.recipe()), hands=grips(plan.prog.segments))))
        out.append(dict(z, cpu_s=round(time.process_time() - t, 1)))
    return dict(plans=out)


def grips(segments):
    """The hands that hold the article at some time and at which sight looks: both of a hand-over, else those that close in Grip (control/sight.py)."""
    names = [s.name for s in segments]
    look = "ab" if {"Receive", "Share"} & {*names} else segments[names.index("Grip")].grip
    return "".join(k for k in "ab" if k in look and any(k in s.grip for s in segments))


def planned(step, batches):
    """({request: row of plans}, {batch: commit}). Raises where a list planned something else, broke, or ran from two commits."""
    from simq import store
    out, commits, same = {}, {}, dict(step=step, arm=ARMS["r8"], robots=ROBOTS)
    for name in batches:
        got = store.results(name)
        if odd := [x for x in got if text({k: v for k, v in x["params"].items() if k != "requests"}) != text(same)]:
            raise ValueError(f"{name} planned another step, another arm or another robot in {len(odd)} of {len(got)} jobs")
        if broken := [x["params"]["requests"] for x in got if x["status"] != "done"]:
            raise ValueError(f"Planning broke in {name}: {broken}")
        ran = {x["commit"] for x in got}
        if len(ran) != 1:
            raise ValueError(f"{name} ran from {len(ran)} commits")
        commits[name] = ran.pop()
        out.update({(r["set"], r["index"]): r for x in got for r in x["record"]["plans"]})
    return out, commits


def walk(step, plan):
    """plan: {request: True where both robots have a plan}. -> (chosen, looked at), both in the order in which the rule comes to them. Raises where the rule comes to a request that nobody has planned."""
    every, rule, looked, run = pool(step), PLAN["draw"][step], {}, []

    def take(some, most, whose):
        """Goes on until ``run`` has so many"""
        for k in some:
            if len(run) >= most:
                return
            if k in run:
                continue
            if k not in plan:
                n = [*some].index(k) + 1
                raise ValueError(f"{whose}: the {n}th in the order, {k[0]} {k[1]}, isn't planned. First python -m plant.trial9 plans {step} EACH WHOLE BATCH ...")
            looked[k] = True
            if plan[k]:
                run.append(k)
    for t in TASKS if rule["each"] else ():
        take([k for k in every if every[k] == t], len(run) + rule["each"], t)
    take([*every], rule["all"], "all tasks")
    return run, [*looked]


def choose(step, *batches):
    """Fixes which requests are run, before any of them is."""
    if file(step).exists():
        raise ValueError(f"{file(step).name} is there already: one draw")
    shut(step)
    rows, commits = planned(step, batches)
    run, looked = walk(step, {k: all(x["refusal"] is None for x in r["robots"].values()) for k, r in rows.items()})
    name = lambda k: f"{k[0]} {k[1]}"
    z = dict(step=step, plans=list(batches), commits=commits, could=len(pool(step)), looked=len(looked), planned=len(rows), no_plan={robot: [[*k, rows[k]["task"], rows[k]["robots"][robot]["refusal"]] for k in looked if rows[k]["robots"][robot]["refusal"]] for robot in ROBOTS},
             tasks=dict(Counter(rows[k]["task"] for k in run)), familiar=sum(rows[k]["familiar"] for k in run), run=[[*k] for k in run], task={name(k): rows[k]["task"] for k in run}, hands={name(k): {x: r["hands"] for x, r in rows[k]["robots"].items()} for k in run},
             path={name(k): {x: r["path"] for x, r in rows[k]["robots"].items()} for k in run})
    save(step, z)
    print(f"{step}: {len(run)} requests of {len(looked)} looked at ({z['could']} could be), {z['tasks']}, {z['familiar']} in familiar rooms. Without a plan: " + "; ".join(f"{robot} {len(v)}: {', '.join(f'{t} {s} {i}' for s, i, t, _ in v) or 'none'}" for robot, v in z["no_plan"].items()))


# --- the list -------------------------------------------------------------------------------------------
def jobs(step):
    z = known(step)
    if "run" not in z:
        raise ValueError(f"First: python -m plant.trial9 choose {step} BATCH ...")
    for name, index in z["run"]:
        for robot, arms in PLAN["jobs"].items():
            for arm, conditions in arms.items():
                looks = trial8.looks(ARMS[arm], z["task"][f"{name} {index}"])
                yield dict(set=name, index=index, controller="camera", conditions=conditions, contacts="all", **ARMS[arm], **ROBOTS[robot], **(dict(entry=ENTRY[robot], keep=dict(robot=robot, arm=arm, stored=None, why=f"round9 {step}")) if looks else {}))


def home():
    """Where the runs of this trial are kept, beside those of study 18 and never among them. They hold what the controller had."""
    from study18 import record
    return record.HOME.with_name("round9-looks") if record.HOME.name == "study18-looks" else record.HOME.parent.parent / "round9-looks" / "try"


def one(p):
    """Entry for the queue. An arm that looks runs through study18/record.py, which is what keeps the true offset at the grip and makes the run a study. Candidate 7 doesn't look and runs as in every list."""
    if "keep" not in p:
        from bodies import trial
        return trial.one(p)
    from study18 import record
    with patch.object(record, "HOME", home()):
        return record.one(p)


# --- one run ---------------------------------------------------------------------------------------------
def off(r):
    """{hand: mm that are left wrong as its jaws begin to close}, by the true offsets of the run itself and the correction that was in force, as far as the arm made it. From judge9/live.py. A hand that didn't come to its grip is not in it."""
    import numpy as np
    z = r.get("study18")
    if not z or not z["looks"]:
        return {}
    path = home() / "runs" / f"{z['run']}.npz"
    if hashlib.sha256(path.read_bytes()).hexdigest() != z["sha256"]:
        raise ValueError(f"{path.name} is not the file that this run wrote")
    with np.load(path) as f:
        meta = json.loads(f["meta"].tobytes().decode())
    out = {}
    for k in "ab":
        name = next((s["name"] for s in meta["segments"] if k in s["grip"]), None)
        there, made = next((p for p in z["true"]["phases"] if p["phase"] == name), None), next((p for p in meta["phases"] if p["phase"] == name), None)
        if name and there and k in meta["looks"][0]["arms"]:
            goal, share = (np.array(made[w][k][:3]) if made and k in made[w] else np.zeros(3) for w in ("goals", "now"))
            out[k] = float(np.linalg.norm(np.array(there["hands"][k]["true_mm"]) + 1e3 * goal * share))
    return out


def looks(r, arm):
    """[(stop, hand, why it was not believed or None)] of a run, by the tests of its own form. What the record rounds away counts as the last reason."""
    if arm != STEP:
        from .strange8 import looks as first
        return [(x["at"], x["hand"], x["why"]) for x in first(r)]
    s, out = PLAN["settings"], []
    for x in (((r["metrics"].get("controller") or {}).get("sight") or {}).get("looks") or ()):
        why = None if x.get("used") else x["why"] if "why" in x else "no hand found" if "off_mm" not in x else "not known well enough" if x["std_mm"] > 1e3 * s["std"] else "fits badly" if x["rest_mm"] > 1e3 * s["rest"] else \
            "the camera looks through the arm" if x["through"] > s["through"] else "another place fits as well" if x["margin"] < s["margin"] else "too large" if math.hypot(*x["off_mm"]) > 1e3 * s["most"] else "differs from what the looks before let expect"
        out.append((x["at"], x.get("hand"), why))
    return out


def row(r, arm):
    from score import verdict, why
    m, ok = r["metrics"], bool(r["delivered_with_touch"])
    return dict(ok=ok, press=(verdict.press_N(r) or 0.) if r["executed"] else 0., where=((m.get("press") or {}).get("phase"), (m.get("press") or {}).get("thing")), refusal=r["refusal"], broke=m.get("broke"), cause=r["refusal"] or r["cause"], task=r["request"]["task"], familiar=r["request"]["familiar"],
                path=r["hashes"].get("path"), end_s=m.get("end_s") or 0., off=off(r) if arm != "r7" else {}, looks=looks(r, arm) if arm != "r7" else [], step_ms=m.get("step_max_ms") or 0., sight_s=(m.get("extra") or {}).get("sight") or 0.,
                first="" if ok or not r["executed"] or m.get("broke") else "; then ".join(f"{t:.1f} s {w}" for t, _, w in why.first(r)[1][:2]))


def lines(batch):
    """[one finished line of the queue after the other], the last one of each job. Read one by one: 200 jobs can have 200 MB."""
    from simq import store
    last, path = {}, store.HOME / "results" / f"{batch}.jsonl"
    if not path.exists():
        raise ValueError(f"{batch} has no results")
    with open(path) as f:
        for n, line in enumerate(f):
            last[json.loads(line)["job"]] = n
    with open(path) as f:
        for n, line in enumerate(f):
            if n in {*last.values()}:
                yield json.loads(line)


def rows(step, batch):
    """-> ({(robot, arm): {(set, index, condition): row}}, commit). Raises where the batch is not the list of the step, where a job is missing or has had one try only, or where a run can't stand in a count."""
    z, want, got, commits, early = known(step), {text(p): p for p in jobs(step)}, set(), set(), []
    out = {(robot, arm): {} for robot, arms in PLAN["jobs"].items() for arm in arms}
    who = lambda p: ("drawn" if "wrist" in p else "simple", next(k for k, v in ARMS.items() if text(v) == text({x: p[x] for x in v})))
    for x in lines(batch):
        p, name = x["params"], f"{x['params'].get('set')} {x['params'].get('index')}"
        if text(p) not in want:
            raise ValueError(f"{batch} has a job that is not in the list of {step}, or with other parameters: {name}")
        got.add(text(p))
        commits.add(x["commit"])
        robot, arm = who(p)
        if x["status"] != "done":
            early += [f"{robot} {arm} {name}"] * (x.get("attempt", 1) < 2)
            new = arm == STEP                   # against the new form, whoever's job it is
            r = dict(ok=not new, press=0., where=(None, None), refusal=None, broke=None, lost=x["status"], cause="the job has no result", task=z["task"][name], familiar=None, path=None, end_s=0., looks=[], step_ms=0., sight_s=0., first="",
                     off={} if arm == "r7" else dict.fromkeys(z["hands"][name][robot], math.inf if new else 0.))
            out[robot, arm].update({(p["set"], p["index"], c): r for c in p["conditions"]})
            continue
        trial8.checked(x, entry="plant.trial9:one", study="keep" in p)
        if odd := {r["stepper"] for r in x["record"]["runs"] if r["executed"]} - {"c"}:
            raise ValueError(f"{name} ran on the stepper {', '.join(sorted(odd))}")
        if [r["condition"]["name"] for r in x["record"]["runs"]] != p["conditions"]:
            raise ValueError(f"{name} has not the conditions that its job asks for")
        out[robot, arm].update({(p["set"], p["index"], r["condition"]["name"]): row(r, arm) for r in x["record"]["runs"]})
    if lack := want.keys() - got:
        raise ValueError(f"{batch} is not finished: {len(lack)} of {len(want)} jobs have no result")
    if len(commits) > 1:
        raise ValueError(f"{batch} ran from more than one commit")
    if early:
        raise ValueError(f"{len(early)} jobs of {batch} have no result after one try: {', '.join(early)}. First python -m simq retry {batch}. After the second try a lost job counts against the new form")
    return out, commits.pop()


# --- counting --------------------------------------------------------------------------------------------
def pairs(z, robots=ROBOTS):
    """[(robot, request and condition, row of candidate 8, row of the new form)]"""
    return [(robot, k, z[robot, "r8"][k], b) for robot in robots for k, b in sorted(z[robot, STEP].items())]


def hands(some):
    """[(robot, key, hand, mm with candidate 8, mm with the new form)] with the rule for unequal ends: who comes to the grip with candidate 8 alone is wrong with the new form at every limit, who comes with the new form
    alone is right with candidate 8."""
    return [(robot, k, h, a["off"].get(h, 0.), b["off"].get(h, math.inf)) for robot, k, a, b in some for h in sorted({*a["off"], *b["off"]})]


def wrong(some, limit=WRONG):
    """[with candidate 8, with the new form]"""
    return [sum(x[n] > limit for x in some) for n in (3, 4)]


def presses(some):
    """[with candidate 8, with the new form], delivered runs above 10 N. What pressed in a job without a result nobody knows: where the new form lost it, candidate 8's presses there don't count either."""
    some = [(a, b) for _, _, a, b in some if not b.get("lost")]
    return [sum(hard(x[n]) for x in some) for n in (0, 1)]


def delivered(some):
    return [sum(x[n]["ok"] for x in some) for n in (2, 3)]


def bent(some):
    """(those with a moved camera or none, those with the turned one)"""
    return [x for x in some if x[1][2] not in TURNED], [x for x in some if x[1][2] in TURNED]


def beside(f, some, of=True):
    """The count f of the runs or hands ``some`` in words, that with the turned camera behind it"""
    say = lambda x: f"{f(x)[0]} -> {f(x)[1]}" + f" of {len(x)}" * of
    moved, turned = bent(some)
    return f"{say(some)} (moved camera or none {say(moved)}, turned camera {say(turned)})"


def judge(z):
    """The bars of plant/plan9.json, one after the other -> [(bar, met, what was counted)]"""
    all_, one, out = pairs(z), {robot: pairs(z, [robot]) for robot in ROBOTS}, []
    h, by = hands(all_), {robot: hands(x) for robot, x in one.items()}
    a, b = wrong(h)
    out.append(("A", 2 * b <= a and all(wrong(x)[1] <= wrong(x)[0] for x in by.values()), f"hands more than {WRONG:g} mm off, candidate 8 -> the new form, both robots {beside(wrong, h)}; " + "; ".join(f"{robot} {beside(wrong, x)}" for robot, x in by.items())))
    far = lambda x: wrong(x, FAR)
    out.append(("A2", all(far(x)[1] <= far(x)[0] and wrong(bent(x)[1])[1] <= wrong(bent(x)[1])[0] for x in by.values()),
                f"hands more than {FAR:g} mm off: " + "; ".join(f"{robot} {beside(far, x)}" for robot, x in by.items()) + f". More than {WRONG:g} mm off with the turned camera alone: " + "; ".join(f"{robot} {wrong(t)[0]} -> {wrong(t)[1]} of {len(t)}" for robot, x in by.items() for t in [bent(x)[1]])))
    old, new = (sum(r["ok"] for k, r in z["drawn", arm].items() if k[2] == "none") for arm in ("r7", STEP))
    out.append(("B", all(delivered(x)[1] >= delivered(x)[0] for x in one.values()) and new >= old,
                "delivered with touch: " + "; ".join(f"{robot} {beside(delivered, x)}" for robot, x in one.items()) + f". At none on the robot as drawn candidate 7 {old}, the new form {new} of {sum(k[2] == 'none' for k in z['drawn', STEP])}"))
    a, b = presses(all_)
    out.append(("C", b <= a + MORE, f"delivered runs above 10 N, both robots {beside(presses, all_)}, at most {a + MORE} allowed; " + "; ".join(f"{robot} {beside(presses, x)}" for robot, x in one.items())))
    return out


def as_if(z):
    """The same runs, as if every program of candidates 7 and 8 that broke inside a finished job had delivered with its hands right."""
    return {w: some if w[1] == STEP else {k: dict(r, ok=True, off=dict.fromkeys(z[w[0], STEP][k]["off"], 0.) | dict.fromkeys(r["off"], 0.) if w[1] != "r7" else {}) if r["broke"] else r for k, r in some.items()} for w, some in z.items()}


def supposed():
    """What the arms take for true without having seen it, as sentences. Those of the new form alone are marked."""
    from score import controllers
    old, new = ({*controllers.assumes(dict(ARMS[k]["options"], planner=ARMS[k]["planner"]), "camera")} for k in ("r8", STEP))
    return [f"{'(the new form) ' if x not in old else ''}{x}" for x in sorted(new, key=lambda x: (x in old, x))]


# --- printing --------------------------------------------------------------------------------------------
def say():
    print(PLAN["said"], PLAN["beside"], PLAN["tried"], sep=".\n", end=".\n")
    for x in PLAN["assumes"]:
        print(f"ASSUMED by the new form: {x}")
    for x in supposed():
        print(f"ASSUMED: {x}")


def bars(counted):
    """counted: what ``judge`` gives -> {bar: "met: ..." or "MISSED: ..."}"""
    return {k: f"{'met' if good else 'MISSED'}: {what}" for k, good, what in counted}


def show(step, z, batch, commit):
    """Every count that the plan asks for, and every run that changes, by name."""
    all_, n = pairs(z), known(step)
    name = lambda robot, k: f"{robot} {n['task'][f'{k[0]} {k[1]}']} {k[0]} {k[1]} {k[2]}"
    of = lambda r: ", ".join(f"{h} {v:.1f}" for h, v in r["off"].items()) or "no hand came to its grip"
    print(f"\n{step}, batch {batch}, commit {commit}: {len(n['run'])} requests, {sum(map(len, z.values()))} runs. " + ("USED requests, a rehearsal of the tool: nothing below decides anything" if step != STEP else "Requests that nobody had run before"))
    print("\nby robot and condition, candidate 8 -> the new form. A hand counts by the rule for unequal ends")
    for robot in ROBOTS:
        for c in PLAN["jobs"][robot][STEP]:
            some = [x for x in pairs(z, [robot]) if x[1][2] == c]
            h = hands(some)
            seven = [r["ok"] for k, r in z.get((robot, "r7"), {}).items() if k[2] == c]
            print(f"{robot} {c}: hands more than " + ", ".join(f"{limit:g} mm {wrong(h, limit)[0]} -> {wrong(h, limit)[1]}" for limit in LIMITS) + f" of {len(h)}; delivered with touch {delivered(some)[0]} -> {delivered(some)[1]} of {len(some)}" + f" (candidate 7 {sum(seven)})" * bool(seven) + f", of these above 10 N {presses(some)[0]} -> {presses(some)[1]}")
    print("\nby task, both robots, candidate 8 -> the new form")
    for t in TASKS:
        some = [x for x in all_ if n["task"][f"{x[1][0]} {x[1][1]}"] == t]
        if some:
            h = hands(some)
            print(f"{t}: hands more than {WRONG:g} mm off {beside(wrong, h)}; " + ", ".join(f"{limit:g} mm {wrong(h, limit)[0]} -> {wrong(h, limit)[1]}" for limit in LIMITS if limit != WRONG) + f"; delivered {beside(delivered, some)}; above 10 N {beside(presses, some, False)}")
    print("\nall conditions, hands off by more than: " + "; ".join(f"{limit:g} mm {beside(lambda x: wrong(x, limit), hands(all_))}" for limit in LIMITS))
    print("\nruns won and lost, candidate 8 -> the new form, hands in mm")
    won, lost = ([(robot, k, a, b) for robot, k, a, b in all_ if (a["ok"], b["ok"]) == x] for x in ((False, True), (True, False)))
    for word, some in (("won ", won), ("LOST", lost)):
        for robot, k, a, b in some:
            print(f"  {word} {name(robot, k)}: {(a if word == 'won ' else b)['cause']}, {(a if word == 'won ' else b)['first']}. Hands {of(a)} -> {of(b)}")
    print(f"  won {len(won)} (turned camera {len(bent(won)[1])}), lost {len(lost)} (turned camera {len(bent(lost)[1])}) of {len(all_)}")
    print("presses that change sides, delivered and above 10 N")
    for robot, k, a, b in all_:
        if hard(a) != hard(b):
            tell = lambda r: f"{r['press']:.1f} N{'' if r['ok'] else ' not delivered'} {r['where'][0]}"
            print(f"  {'above' if hard(b) else 'no longer above'}: {name(robot, k)}: {tell(a)} -> {tell(b)}")
    print("hands that the new form sets wrong and candidate 8 does not")
    for robot, k, h, x, y in hands(all_):
        if y > WRONG >= x:
            print(f"  {name(robot, k)} {h}: {x:.1f} -> {f'{y:.1f} mm' if y < math.inf else 'did not come to its grip'}")
    for arm in ("r8", STEP):
        every = [(robot, k, *x) for robot in ROBOTS for k, r in sorted(z[robot, arm].items()) for x in r["looks"]]
        not_ = [x for x in every if x[4]]
        print(f"looks of {SAYS[arm]}: {len(not_)} of {len(every)} not believed (turned camera {len(bent(not_)[1])} of {len(bent(every)[1])}): " + (", ".join(f"{v} {w}" for w, v in Counter(x[4] for x in not_).most_common()) or "none"))
    which = defaultdict(list)
    for robot, k, *_, b in all_:
        for at, h, why in b["looks"]:
            if why:
                which[name(robot, k).rsplit(" ", 1)[0]].append(f"{k[2]} {at} {h or ''} ({why})")
    for who, what in which.items():
        print(f"  not believed by the new form, {who}: {', '.join(what)}")
    for arm in ("r8", STEP):
        steps = sorted(((r["step_ms"], name(robot, k)) for robot in ROBOTS for k, r in z[robot, arm].items()), reverse=True)
        slow = max(r["sight_s"] for robot in ROBOTS for r in z[robot, arm].values())
        print(f"{SAYS[arm]}: longest step {steps[0][0]:.0f} ms, wall time of this computer ({steps[0][1]}), in the middle {steps[len(steps) // 2][0]:.0f}, where a look is charged 2,000; sight took at most {slow:.1f} s of its 14")
    still = [name(robot, k) for robot, k, a, b in all_ if (a["ok"] and not a.get("lost") and not a["off"]) or (b["ok"] and not b.get("lost") and not b["off"])]
    print(f"delivered runs of an arm that looks in which no hand was measured: {', '.join(still) or 'none'}")
    ran = [(w, k, r) for w, some in z.items() for k, r in some.items() if w[1] != "r7" and r["path"]]
    odd = sorted({name(w[0], k) for w, k, r in ran if r["path"] != n["path"][f"{k[0]} {k[1]}"][w[0]]})
    print(f"the program that ran is the one that was planned before the draw in {len(ran) - sum(r['path'] != n['path'][f'{k[0]} {k[1]}'][w[0]] for w, k, r in ran)} of {len(ran)} runs of candidate 8 and the new form" + f". NOT in {', '.join(odd)}" * bool(odd))
    for word, key in (("broken programs", "broke"), ("jobs without a result after two tries, counted against the new form", "lost"), ("refused", "refusal")):
        some = [f"{SAYS[w[1]]} {name(w[0], k)}" for w, x in z.items() for k, r in x.items() if r.get(key)]
        print(f"{word}: {len(some)} runs" + "".join(f"; {x}" for x in some))
    return won, lost


def read(step, batch, write=None):
    z, commit = rows(step, batch)
    n = known(step)
    if write and "state" in n:
        raise ValueError(f"The outcome of {step} is written already")
    say()
    won, lost = show(step, z, batch, commit)
    counted = judge(z)
    stays, told = all(good for _, good, _ in counted), bars(counted)
    print("\nTHE BARS, word for word, and what was counted")
    for k, text_ in PLAN["bars"].items():
        print("\n".join(text_))
        print(f"  {k} {told[k]}" if k in told else f"  {k}: {'met before the draw' if known('before').get('met') else 'NOT WRITTEN DOWN'}, plant/jobs/r9/before.json")
    print(PLAN["decides"])
    more = {}
    if any(r["broke"] for w, x in z.items() if w[1] != STEP for r in x.values()):
        second = judge(as_if(z))
        more = dict(as_if_these_had_delivered=dict(stays=all(good for _, good, _ in second), bars=bars(second)))
        print("once more as if the broken programs of candidates 7 and 8 had delivered with their hands right, which decides nothing:\n" + "\n".join(f"  {k} {x}" for k, x in bars(second).items()))
    state = "rehearsal" if step != STEP else "stays" if stays else "out"
    print(f"{step}: " + (f"a rehearsal on used requests. No bar is decided here (they would be {'met' if stays else 'missed'})" if step != STEP else "STAYS, every bar is met. The lead decides what comes next" if stays else f"OUT. {PLAN['missed']}"))
    if write:
        listed = lambda some: [[robot, *k] for robot, k, *_ in some]
        table = {f"{robot} {c}": dict(hands=len(h), off={f"{limit:g} mm": wrong(h, limit) for limit in LIMITS}, runs=len(some), delivered=delivered(some), above_10N=presses(some)) for robot in ROBOTS for c in PLAN["jobs"][robot][STEP] for some in [[x for x in pairs(z, [robot]) if x[1][2] == c]] for h in [hands(some)]}
        save(step, dict(n, batch=batch, commit=commit, state=state, bars=told, counts=table, candidate7={c: sum(r["ok"] for k, r in z["drawn", "r7"].items() if k[2] == c) for c in PLAN["jobs"]["drawn"]["r7"]}, won=listed(won), lost=listed(lost), **more))
    return state


def note(step, *words):
    z = known(step)
    if not z or not words:
        raise ValueError("note STEP TEXT, for a step that has a file")
    save(step, dict(z, notes=[*z.get("notes", ()), " ".join(words)]))


# --- bar D -----------------------------------------------------------------------------------------------
def same(robot):
    """[(stored batch, its parameters, the job, fields that are left aside)] by THE RULE FOR BAR D"""
    from simq import store
    there = {name: {} for name in BATCHES}
    with store.connect() as db:                 # names and parameters alone
        for name in BATCHES:
            for params, in db.execute("SELECT params FROM jobs WHERE batch = ?", (name,)):
                p = json.loads(params)
                if p["options"].get("sight"):
                    there[name][p["set"], p["index"]] = p
    task = lambda k: same8.task(k) if k[0] == "dev150" else unused.pool()[k][0]
    order = lambda name: sorted(there[name], key=lambda k: hashlib.sha256(f"round9|same|{k[0]}|{k[1]}".encode()).hexdigest())

    def first(name, count, but):
        """The first so many of as many tasks"""
        seen = {}
        for k in order(name):
            if task(k) not in but:
                seen.setdefault(task(k), k)
        return [*seen.values()][:count]
    of = lambda name, t: [k for k in order(name) if task(k) == t]
    if robot == "more":
        have, before = {k[:2] for name in ("p3r-drawn", "p3r-joint") for k, r in same8.runs(name, [*there[name].values()]).items() if r["executed"]}, {(x[2]["set"], x[2]["index"]) for x in same("simple")}
        some = [("p3r-drawn", next(k for k in of("p3r-drawn", "shelf") if k in have)), ("p3r-joint", next(k for k in order("p3r-joint") if k in have - before and task(k) not in ("handoff", "bin", "shelf")))]
    elif robot == "drawn":
        some = [("p3r-drawn", k) for k in of("p3r-drawn", "handoff")[:2] + first("p3r-drawn", 2, ("handoff",))]
    else:
        some = [("r8-sight", k) for k in [("fresh7", 313), ("homesfive", 101)] + first("r8-sight", 2, ("handoff", "bin", "shelf"))]
        some += [("p3r-joint", k) for k in [("fresh7", 338), of("p3r-joint", "bin")[0], of("p3r-joint", "shelf")[0]] + first("p3r-joint", 1, ("handoff", "bin", "shelf"))] + [("r8-nearer", ("fresh7", 325))]
    out = []
    for name, k in some:
        p = there[name][k]
        job = p if name == "r8-nearer" else dict(p, **plain(ARMS["r8"]))
        if name.startswith("p3r-") and text(job) != text(p):
            raise ValueError(f"{name} {k} did not run with candidate 8 as it stands")
        out.append((name, p, job, ("options",) if name == "r8-sight" else ()))
    return out


def check(simple, drawn, more, off_, write=None):
    """Bar D. Exit 1 where a run differs, is missing, or has no whole check of its frames."""
    count, handovers, lacks, commits, lists = Counter(), set(), [], set(), dict(simple=simple, drawn=drawn, more=more)
    for robot, batch in lists.items():
        for x in lines(batch):
            commits.add(x["commit"])
            if x["status"] != "done":
                raise ValueError(f"{batch}: {x['params']['set']} {x['params']['index']} has no result")
            trial8.checked(x, entry=ENTRY["simple" if robot == "simple" else "drawn"])
            count["frames checked"] += sum("frames" in r["metrics"] for r in x["record"]["runs"] if trial8.looks(x["params"], r["request"]["task"]))
        for stored, was, now, aside in same(robot):
            old, new = same8.runs(stored, [was]), same8.runs(batch, [now])
            for c in now["conditions"]:
                k = now["set"], now["index"], c
                odd = same8.differ(old[k], new[k], aside) if k in old and k in new else [("the run", k in old, k in new)]
                count["runs"] += 1
                count["equal"] += not odd
                if k in new:
                    handovers |= {k[:2]} if new[k]["request"]["task"] == "handoff" and new[k]["executed"] else set()
                    count["moved"] += new[k]["executed"]
                    count["with sight"] += trial8.looks(now, new[k]["request"]["task"])
                if odd:
                    lacks.append(f"{robot} {stored} {' '.join(map(str, k))}: {len(odd)} fields differ: " + "; ".join(f"{f} {x!r} -> {y!r}"[:200] for f, x, y in odd[:6]))
            print(f"{robot}, stored in {stored}: {new[k]['request']['task'] if k in new else '?'} {now['set']} {now['index']}, {len(now['conditions'])} runs" + ", without the options" * bool(aside))
    print("\nround 6 with everything off")
    want = [same8.job("off", *k) for k in same8.drawn("off")[:OFF]]
    six = same8.check("off", off_, OFF) == 0
    commits |= {x["commit"] for x in lines(off_)}
    met = six and not lacks and count["equal"] == count["runs"] and count["frames checked"] == count["with sight"] and len(handovers) >= HANDOVERS and len(commits) == 1
    print(f"\ncandidate 8 as it stands: {count['equal']} of {count['runs']} runs on {sum(len(same(x)) for x in lists)} requests equal in every field, the robot moved in {count['moved']} of them, {len(handovers)} hand-overs that moved among them; frames checked in {count['frames checked']} of {count['with sight']} runs with sight. "
          f"{same7.uncompared()}. Commit {', '.join(sorted(commits))}", *lacks, sep="\n  ")
    for x in PLAN["bars"]["D"]:
        print(f"{x}\n  {'met' if met else 'MISSED'}")
    if write:
        save("before", dict(about="Bar D of plant/plan9.json, before the draw. Everything simulated", met=met, commit=sorted(commits), batches=[*lists.values(), off_], runs=count["runs"], equal=count["equal"], moved=count["moved"], requests=[[name, p["set"], p["index"]] for robot in lists for name, _, p, _ in same(robot)],
                                 handovers_that_moved=sorted([*k] for k in handovers), frames_checked=count["frames checked"], with_sight=count["with sight"], round6_with_everything_off=dict(equal=six, requests=[[*k] for k in same8.drawn("off")[:OFF]], runs=sum(len(p["conditions"]) for p in want)),
                                 not_compared=same7.uncompared(), options_left_aside="r8-sight alone, whose arm had not yet what acts on bins", **({"traced": x} if (x := known("before").get("traced")) else {})))
    return int(not met)


def traced(*words):
    if not words:
        raise ValueError("traced TEXT: who has traced which inputs at which commit, and what came out")
    save("before", dict(known("before"), traced=" ".join(words)))


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    lists = dict(order=lambda step: map(list, pool(step)), plans=planning, jobs=jobs, same=lambda robot: [x[2] for x in same(robot)])
    if what in lists:
        for job in lists[what](*given):
            print(json.dumps(job))
    elif what == "check":
        sys.exit(check(*given))
    elif what == "say":
        say()
        print(*(x for some in PLAN["bars"].values() for x in some), PLAN["decides"], PLAN["expected"], PLAN["gain"], sep="\n")
    elif what in ("choose", "read", "note", "traced"):
        dict(choose=choose, read=read, note=note, traced=traced)[what](*given)
    else:
        print(__doc__)
