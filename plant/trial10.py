"""The one trial of the step look of round 10, the third and last form of sight for one article in one hand and for hand-overs: draw, plan, list, reader. Development only, everything simulated.
OUT, read once (batch r10-look at feac1b53, plant/jobs/r10/look.json): GAIN and NO HARM are met, PRESSES is missed, 6 more delivered runs above 10 N where 4 were allowed.
On tasks of one hand, 423 of its 486 runs, it is a second look at the second form (control/fitted.py), which its trial in round 9 put out; it doesn't undo that result. So there is no candidate 10 and no fourth form.

    python -m plant.trial10 same simple|drawn|step    bar D: 16 and 4 jobs of candidate 8 as it stands, and 2 of the step, whose runs are all stored (THE RULE FOR BAR D below). Entry score.run:one, for drawn bodies.trial:one
    python -m plant.trial10 check SIMPLE DRAWN STEP OFF [write]     these three lists, and OFF, the 8 jobs of python -m plant.same8 jobs off 8 (round 6 with everything off, four hand-overs), against the stored runs, field by field.
                                                  write: plant/jobs/r10/before.json
    python -m plant.trial10 traced TEXT           who has traced the new inputs of the step, and what came out. Beside bar D in that file
    python -m plant.trial10 lead before TEXT      the answers of the lead to the two questions of the brief, in the same file. Only when all three are there a fresh request may be planned
    python -m plant.trial10 order STEP GROUP      the requests that may be drawn, in the order of the rule. Names only. GROUP: tight or wide
    python -m plant.trial10 plans STEP TIGHT EACH WHOLE [BATCH ...]     planning alone, for both robots: the first TIGHT in the order of the group tight, and of the group wide the first EACH of every task and the first WHOLE of all, without
                                                  those that the lists BATCH have planned. "plans look 121 3 30" asks for all 121 of the first group. Entry plant.trial10:plans
    python -m plant.trial10 choose STEP BATCH ... walks the rule through these plans and writes plant/jobs/r10/STEP.json. It says what has to be planned first where a plan is missing. COMMIT IT before the next line
    python -m plant.trial10 lead look TEXT        where the rule says to ask the lead before a run (8 to 23 tight requests): his answer
    python -m plant.trial10 jobs STEP             the list: 216 jobs. Entry plant.trial10:one. One batch, one commit
    python -m plant.trial10 read STEP BATCH [write]     every bar, once, when all jobs are done. write: puts the outcome into plant/jobs/r10/STEP.json
    python -m plant.trial10 note STEP TEXT        one more sentence for that file
    python -m plant.trial10 say                   what stands beside every number, the bars word for word and the expectation

STEP is look, the trial, or rehearsal: the same tool from end to end on 4 USED requests, whose bars decide nothing. Question, settings, rule, bars, reading and expectation stand in plant/plan10.json, committed before any fresh
request was planned. Lists go in with --track pkg3 --priority 25 --timeout 7200.

THE RULE FOR BAR D, written before any of its jobs ran. Order sha256("round10|same|SET|INDEX") over the requests that the stored list has run with a program: where nothing moved there is little to compare.
simple    of the gate of candidate 8 (p3r-r8 and p3r-r8-turned) the first four hand-overs, the first shelf, the first that two hands hold (bowl, plate, bin) and the first of each of two other tasks. Each is asked for twice, in the
          words of the two stored lists, so that every field can be compared. 8 requests, 16 jobs, 48 runs
drawn     of p3r-drawn, without those 8, the first hand-over and the first of each of three other tasks. 4 requests, 12 runs
step      the two jobs of the judge of round 10 with the same settings by task (j10-more: hand-over once03 70, plate once01 108). They show that the step of this tree is the one that he ran. No part of the bar
"""
from collections import Counter, defaultdict
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import sys

from . import candidate8, same7, same8, trial8, trial9, unused
from .trial7 import hard
from .trial9 import ROBOTS, lines, plain, text

PLAN = json.loads((Path(__file__).resolve().parent / "plan10.json").read_text())
STEP, GROUPS, TASKS, ROOM = "look", ("tight", "wide"), PLAN["tasks"], PLAN["room_mm"]
OLD = candidate8.ARMS["r8"]
ARMS = dict(r8=OLD, look=dict(OLD, options=dict(OLD["options"], sight=dict(OLD["options"]["sight"], more={t: dict(second=True, sent=True) for t in TASKS}))))
SAYS = dict(r8="candidate 8", look="look")
ENTRY = "plant.trial10:one"
EACH = 8                    # requests in one job that plans
LIMITS = 8., 10., 12., 15.  # N
HANDOVERS = 4               # at least, among what bar D compares
OFF = 8                     # jobs of python -m plant.same8 jobs off
TWO = "bowl", "plate", "bin"        # two hands hold one article
GATE, DRAWN, JUDGE = ("p3r-r8", "p3r-r8-turned"), "p3r-drawn", "j10-more"


# --- files of the trial ---------------------------------------------------------------------------------
def file(step):
    return unused.LAST / f"{step}.json"


def known(step):
    return json.loads(file(step).read_text()) if file(step).exists() else {}


def save(step, z):
    file(step).parent.mkdir(parents=True, exist_ok=True)
    file(step).write_text("{\n" + ",\n".join(f" {json.dumps(k)}: {json.dumps(v)}" for k, v in z.items()) + "\n}\n")


def added(step, key, words):
    """Somebody's sentence beside what the file of this step has already"""
    if not words or not any(w.strip() for w in words):
        raise ValueError(f"{key} needs a TEXT: who says what")
    save(step, dict(known(step), **{key: " ".join(words)}))


# --- which requests -------------------------------------------------------------------------------------
@lru_cache(None)
def open_sets():
    """{(set, index): (task, familiar)} of the 600 used requests of the gate"""
    from score import sets
    return {(name, i): (q["task"], q["familiar"]) for name in candidate8.SETS for i in range(150) for q in [sets.request(name, i)]}


def pool(step, group):
    """{(set, index): task} that may be drawn for this group, in the order of the rule."""
    if step not in PLAN["draw"] or group not in GROUPS:
        raise ValueError(f"STEP is one of {', '.join(PLAN['draw'])}, GROUP one of {', '.join(GROUPS)}")
    some = unused.left(but=STEP) if step == STEP else open_sets()
    some = {k: task for k, (task, home) in some.items() if (task in PLAN["narrow"] and not home if group == "tight" else task in TASKS)}
    return {k: some[k] for k in sorted(some, key=lambda k: hashlib.sha256(f"round10|{PLAN['words'][step][group]}|{k[0]}|{k[1]}".encode()).hexdigest())}


def shut(step):
    """Raises where a fresh request must not be planned yet (PLAN, before)."""
    from score import verdict
    if any(verdict.study(dict(options=dict(x["options"], planner=x["planner"]))) for x in ARMS.values()):
        raise ValueError("An option of an arm is still a study (score/verdict.py)")
    z = known("before")
    lack = [say for key, say in (("met", "bar D is not written down as met"), ("traced", "nobody has traced the new inputs"), ("lead", "the lead has not answered the two questions of the brief")) if not z.get(key)]
    if step == STEP and lack:
        raise ValueError(f"Not yet: {', '.join(lack)}. {PLAN['before']}")


def planning(step, tight, each, whole, *batches):
    shut(step)
    have, seen, some = planned(step, batches)[0], Counter(), [*pool(step, "tight")][:int(tight)]
    for n, (k, task) in enumerate(pool(step, "wide").items()):
        seen[task] += 1
        some += [k] * (seen[task] <= int(each) or n < int(whole))
    some = [k for k in dict.fromkeys(some) if k not in have]
    for n in range(0, len(some), EACH):
        yield dict(step=step, requests=some[n:n + EACH], arm=OLD, robots=ROBOTS)


def plans(p):
    """Entry for the queue. Plans the requests of a job as score.run does, for each robot from its own picture, and notes the room that the plan leaves. Nothing is simulated, and no error is drawn but those of the camera."""
    import time
    import bodies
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
            z["robots"][robot] = dict(refusal=plan.refusal, **({} if plan.prog is None else dict(path=run.sha(plan.prog.recipe()), room_mm=float(plan.prog.notes["clearance_mm"]))))
        out.append(dict(z, cpu_s=round(time.process_time() - t, 1)))
    return dict(plans=out)


def planned(step, batches):
    """({request: row of plans}, {batch: commit}). Raises where a list planned something else, broke, or ran from two commits."""
    from simq import store
    out, commits, same_ = {}, {}, dict(step=step, arm=OLD, robots=ROBOTS)
    for name in batches:
        got = store.results(name)
        if odd := [x for x in got if text({k: v for k, v in x["params"].items() if k != "requests"}) != text(same_)]:
            raise ValueError(f"{name} planned another step, another arm or another robot in {len(odd)} of {len(got)} jobs")
        if broken := [x["params"]["requests"] for x in got if x["status"] != "done"]:
            raise ValueError(f"Planning broke in {name}: {broken}")
        ran = {x["commit"] for x in got}
        if len(ran) != 1:
            raise ValueError(f"{name} ran from {len(ran)} commits")
        commits[name] = ran.pop()
        out.update({(r["set"], r["index"]): r for x in got for r in x["record"]["plans"]})
    return out, commits


def room(r):
    """mm that the plan for the simple robot leaves, or None where one of the two robots has no plan"""
    return None if any(x["refusal"] for x in r["robots"].values()) else r["robots"]["simple"]["room_mm"]


def walk(step, rooms):
    """rooms: {request: what ``room`` says}. -> ({group: chosen}, {group: looked at}), in the order in which the rule comes to them. Raises where the rule comes to a request that nobody has planned."""
    rule, run, looked = PLAN["draw"][step], {g: [] for g in GROUPS}, {g: {} for g in GROUPS}

    def take(group, some, most, whose):
        """Goes on until the group has so many"""
        for n, k in enumerate(some, 1):
            if len(run[group]) >= most:
                return
            if k in run[group]:
                continue
            if k not in rooms:
                raise ValueError(f"{group}, {whose}: the {n}th in the order, {k[0]} {k[1]}, isn't planned. First python -m plant.trial10 plans {step} TIGHT EACH WHOLE BATCH ...")
            looked[group][k] = True
            if rooms[k] is not None and (rooms[k] < ROOM) == (group == "tight"):
                run[group].append(k)
    take("tight", [*pool(step, "tight")], rule["tight"], "all tasks")
    every = pool(step, "wide")
    for t in TASKS if rule["each"] else ():
        take("wide", [k for k in every if every[k] == t], len(run["wide"]) + rule["each"], t)
    take("wide", [*every], rule["wide"], "all tasks")
    return run, {g: [*x] for g, x in looked.items()}


def choose(step, *batches):
    """Fixes which requests are run, before any of them is."""
    if file(step).exists():
        raise ValueError(f"{file(step).name} is there already: one draw")
    shut(step)
    rule, (got, commits) = PLAN["draw"][step], planned(step, batches)
    run, looked = walk(step, {k: room(r) for k, r in got.items()})
    name, every, seen = lambda k: f"{k[0]} {k[1]}", [k for g in GROUPS for k in run[g]], [*dict.fromkeys(k for g in GROUPS for k in looked[g])]
    supply = "go" if len(run["tight"]) >= rule["same_bars_from"] else "ask" if len(run["tight"]) >= rule["ask_from"] else "not shown"
    z = dict(step=step, plans=list(batches), commits=commits, could={g: len(pool(step, g)) for g in GROUPS}, looked={g: len(x) for g, x in looked.items()}, planned=len(got), supply=supply,
             no_plan={robot: [[*k, got[k]["task"], got[k]["robots"][robot]["refusal"]] for k in seen if got[k]["robots"][robot]["refusal"]] for robot in ROBOTS}, tasks={g: dict(Counter(got[k]["task"] for k in run[g])) for g in GROUPS},
             familiar={g: sum(got[k]["familiar"] for k in run[g]) for g in GROUPS}, run=[[*k] for k in every], group={name(k): g for g in GROUPS for k in run[g]}, task={name(k): got[k]["task"] for k in every},
             room_mm={name(k): {robot: round(x["room_mm"], 2) for robot, x in got[k]["robots"].items()} for k in every}, path={name(k): {robot: x["path"] for robot, x in got[k]["robots"].items()} for k in every},
             **(dict(state="not shown") if supply == "not shown" else {}))
    save(step, z)
    for g in GROUPS:
        print(f"{step}, {g}: {len(run[g])} requests of {z['looked'][g]} looked at ({z['could'][g]} could be), {z['tasks'][g]}, {z['familiar'][g]} in familiar rooms")
    print("Without a plan: " + "; ".join(f"{robot} {len(v)}: {', '.join(f'{t} {s} {i}' for s, i, t, _ in v) or 'none'}" for robot, v in z["no_plan"].items()))
    print(dict(go="The bars hold as they are written", ask="ASK THE LEAD before a run (python -m plant.trial10 lead look TEXT)", **{"not shown": "NOT SHOWN: too few tight requests are left, nothing runs"})[supply])


# --- the list -------------------------------------------------------------------------------------------
def jobs(step):
    z = known(step)
    if "run" not in z:
        raise ValueError(f"First: python -m plant.trial10 choose {step} BATCH ...")
    if z["supply"] == "not shown" or z["supply"] == "ask" and not z.get("lead"):
        raise ValueError(f"{sum(g == 'tight' for g in z['group'].values())} tight requests: {PLAN['rule'][2]}")
    for name, index in z["run"]:
        for robot, conditions in PLAN["jobs"].items():
            for arm in ARMS.values():
                yield dict(set=name, index=index, controller="camera", conditions=conditions, contacts="all", **arm, **ROBOTS[robot])


def one(p):
    """Entry for the queue, so that both robots stand in one batch: the robot as drawn runs as in every list of it, the simple one as in the gate."""
    from bodies import trial
    from score import run
    return trial.one(p) if "wrist" in p else run.one(p)


# --- one run ---------------------------------------------------------------------------------------------
def row(r):
    from score import verdict, why
    m, ok = r["metrics"], bool(r["delivered_with_touch"])
    c = m.get("controller") or {}
    return dict(ok=ok, press=(verdict.press_N(r) or 0.) if r["executed"] else 0., where=((m.get("press") or {}).get("phase"), (m.get("press") or {}).get("thing")), refusal=r["refusal"], broke=m.get("broke"), cause=r["refusal"] or r["cause"],
                task=r["request"]["task"], path=r["hashes"].get("path"), end_s=m.get("end_s") or 0., anew=[x["hand"] for x in (c.get("anew") or {}).get("hands", ())], step_ms=m.get("step_max_ms") or 0.,
                first="" if ok or not r["executed"] or m.get("broke") else "; then ".join(f"{t:.1f} s {w}" for t, _, w in why.first(r)[1][:2]))


def rows(step, batch):
    """-> ({(robot, arm): {(set, index, condition): row}}, commit). Raises where the batch is not the list of the step, where a job is missing or has had one try only, or where a run can't stand in a count."""
    z, want, got, commits, early = known(step), {text(p): p for p in jobs(step)}, set(), set(), []
    out = {(robot, arm): {} for robot in ROBOTS for arm in ARMS}
    for x in lines(batch):
        p, name = x["params"], f"{x['params'].get('set')} {x['params'].get('index')}"
        if text(p) not in want:
            raise ValueError(f"{batch} has a job that is not in the list of {step}, or with other parameters: {name}")
        got.add(text(p))
        commits.add(x["commit"])
        robot, arm = "drawn" if "wrist" in p else "simple", next(k for k, v in ARMS.items() if text(v) == text({a: p[a] for a in v}))
        if x["status"] != "done":
            early += [f"{robot} {arm} {name}"] * (x.get("attempt", 1) < 2)
            r = dict(ok=arm != STEP, press=0., where=(None, None), refusal=None, broke=None, lost=x["status"], cause="the job has no result", task=z["task"][name], path=None, end_s=0., anew=[], step_ms=0., first="")     # against look, whoever's job it is
            out[robot, arm].update({(p["set"], p["index"], c): r for c in p["conditions"]})
            continue
        trial8.checked(x, entry=ENTRY, study=False)
        if odd := {r["stepper"] for r in x["record"]["runs"] if r["executed"]} - {"c"}:
            raise ValueError(f"{name} ran on the stepper {', '.join(sorted(odd))}")
        if [r["condition"]["name"] for r in x["record"]["runs"]] != p["conditions"]:
            raise ValueError(f"{name} has not the conditions that its job asks for")
        out[robot, arm].update({(p["set"], p["index"], r["condition"]["name"]): row(r) for r in x["record"]["runs"]})
    if lack := want.keys() - got:
        raise ValueError(f"{batch} is not finished: {len(lack)} of {len(want)} jobs have no result")
    if len(commits) > 1:
        raise ValueError(f"{batch} ran from more than one commit")
    if early:
        raise ValueError(f"{len(early)} jobs of {batch} have no result after one try: {', '.join(early)}. First python -m simq retry {batch}. After the second try a lost job counts against look")
    return out, commits.pop()


# --- counting --------------------------------------------------------------------------------------------
def pairs(z):
    """[(robot, (set, index, condition), row of candidate 8, row of look)]"""
    return [(robot, k, z[robot, "r8"][k], b) for robot in ROBOTS for k, b in sorted(z[robot, STEP].items())]


def of(group, some, groups):
    """The pairs of this group. groups: {"SET INDEX": group}, from the file of the draw"""
    return [x for x in some if groups[f"{x[1][0]} {x[1][1]}"] == group]


def delivered(some):
    """[with candidate 8, with look]"""
    return [sum(x[n]["ok"] for x in some) for n in (2, 3)]


def presses(some, limit=None):
    """[with candidate 8, with look], delivered runs above 10 N or above ``limit``. What pressed in a job without a result nobody knows: where look lost it, the presses of candidate 8 there don't count either."""
    return [sum(hard(x[n]) if limit is None else x[n]["ok"] and x[n]["press"] > limit for x in some if not x[3].get("lost")) for n in (2, 3)]


def changed(some):
    """[runs won, runs lost] by look"""
    return [sum(x[m]["ok"] and not x[n]["ok"] for x in some) for n, m in ((2, 3), (3, 2))]


def requests(some):
    """{(set, index): runs that look delivers more there, both robots and all conditions together}"""
    out = Counter()
    for _, k, a, b in some:
        out[k[:2]] += b["ok"] - a["ok"]
    return dict(out)


def both(some):
    """The runs that both sides deliver, without jobs that have no result"""
    return [x for x in some if x[2]["ok"] and x[3]["ok"] and not x[2].get("lost") and not x[3].get("lost")]


def camera(c):
    return "no errors" if c == "none" else "turned camera" if c.endswith("-turned") else "moved camera"


def beside(f, some, arrow=" -> "):
    """The count f of these runs in words, and in brackets without errors, with the moved camera and with the turned one"""
    say = lambda x: f"{f(x)[0]}{arrow}{f(x)[1]} of {len(x)}"
    return f"{say(some)} ({', '.join(f'{name} {say([x for x in some if camera(x[1][2]) == name])}' for name in ('no errors', 'moved camera', 'turned camera'))})"


def each(f, some, arrow=" -> "):
    """The same, and once more for each robot apart"""
    return "; ".join([f"both robots {beside(f, some, arrow)}"] + [f"{robot} {beside(f, [x for x in some if x[0] == robot], arrow)}" for robot in ROBOTS])


def judge(z, groups):
    """The bars of plant/plan10.json, one after the other -> [(bar, met, what was counted)]"""
    n, all_ = PLAN["numbers"], pairs(z)
    tight, wide = (of(g, all_, groups) for g in GROUPS)
    by, (won, lost) = requests(tight), changed(tight)
    better, worse = sum(v > 0 for v in by.values()), sum(v < 0 for v in by.values())
    a, b = delivered(wide)
    was, now = presses(all_)
    return [("GAIN", better - worse >= n["better"] and won - lost >= n["won"], f"tight, {len(by)} requests: {better} better and {worse} worse, {better - worse:+d} where {n['better']:+d} is asked for; {won} runs won and {lost} lost, {won - lost:+d} where {n['won']:+d} is asked for. "
             f"Delivered with touch, candidate 8 -> look, {each(delivered, tight)}"),
            ("NO HARM", a - b <= n["fewer"], f"wide, {len(requests(wide))} requests: {b - a:+d} runs where {-n['fewer']} is allowed. Delivered with touch, candidate 8 -> look, {each(delivered, wide)}"),
            ("PRESSES", now - was <= n["press"], f"{now - was:+d} delivered runs above 10 N where {n['press']:+d} is allowed. Candidate 8 -> look, {each(presses, all_)}")]


def as_if(z):
    """The same runs, as if every program of candidate 8 that broke inside a finished job had delivered."""
    return {w: some if w[1] == STEP else {k: dict(r, ok=True) if r["broke"] else r for k, r in some.items()} for w, some in z.items()}


def supposed():
    """What the arms take for true without having seen it, as sentences. Those of look alone are marked."""
    from score import controllers
    old, new = ({*controllers.assumes(dict(ARMS[k]["options"], planner=ARMS[k]["planner"]), "camera")} for k in ARMS)
    return [f"{'(look) ' if x not in old else ''}{x}" for x in sorted(new, key=lambda x: (x in old, x))]


# --- printing --------------------------------------------------------------------------------------------
def say():
    print(PLAN["said"], PLAN["beside"], PLAN["not_new"], PLAN["tried"], sep=".\n", end=".\n")
    for x in PLAN["assumes"]:
        print(f"ASSUMED by look: {x}")
    for x in supposed():
        print(f"ASSUMED: {x}")


def words():
    """The bars, word for word"""
    return [*PLAN["bars"].values(), PLAN["together"], PLAN["no_bar"], PLAN["decides"]]


def bars(counted):
    """counted: what ``judge`` gives -> {bar: "met: ..." or "MISSED: ..."}"""
    return {k: f"{'met' if good else 'MISSED'}: {what}" for k, good, what in counted}


def show(step, z, batch, commit):
    """Every count that the plan asks for, and every run that changes, by name."""
    all_, n = pairs(z), known(step)
    task, by = (lambda x: n["task"][f"{x[1][0]} {x[1][1]}"]), {g: of(g, pairs(z), n["group"]) for g in GROUPS}
    name = lambda robot, k: f"{robot} {n['task'][f'{k[0]} {k[1]}']} {k[0]} {k[1]} {k[2]} ({n['group'][f'{k[0]} {k[1]}']}, {n['room_mm'][f'{k[0]} {k[1]}']['simple']:.1f} mm)"
    print(f"\n{step}, batch {batch}, commit {commit}: {len(n['run'])} requests, {sum(map(len, z.values()))} runs. " + ("USED requests, a rehearsal of the tool: nothing below decides anything" if step != STEP else "Requests that nobody had run before"))
    print("\nby group, robot and condition, candidate 8 -> look, delivered with touch and of these above 10 N")
    for g in GROUPS:
        for robot in ROBOTS:
            for c in PLAN["jobs"][robot]:
                some = [x for x in by[g] if x[0] == robot and x[1][2] == c]
                print(f"{g} {robot} {c}: {delivered(some)[0]} -> {delivered(some)[1]} of {len(some)}, above 10 N {presses(some)[0]} -> {presses(some)[1]}")
    cuts = {g: by[g] for g in GROUPS} | {"both groups": all_} | {f"{dict(handoff='hand-overs', palmbrush='palm brushes').get(t, t + 's')} alone": [x for x in all_ if task(x) == t] for t in TASKS}
    cuts |= {"without hand-overs": [x for x in all_ if task(x) != "handoff"], "without racks": [x for x in all_ if task(x) != "rack"]}
    print("\ndelivered with touch, runs won and lost, and delivered runs above 10 N, each robot apart")
    for what, some in cuts.items():
        if some:
            print(f"{what}: {each(delivered, some)}\n  won and lost {each(changed, some, ' and ')}\n  above 10 N {each(presses, some)}")
    print("\npresses, without a bar")
    for limit in LIMITS:
        print(f"above {limit:g} N: delivered {each(lambda x: presses(x, limit), all_)}\n  of the runs that both deliver {each(lambda x: presses(x, limit), both(all_))}")
    new = [x for x in all_ if x[3]["ok"] and not x[2]["ok"]]
    print(f"newly delivered runs above 10 N: {sum(hard(x[3]) for x in new)} of {len(new)} (turned camera {sum(hard(x[3]) for x in new if camera(x[1][2]) == 'turned camera')} of {sum(camera(x[1][2]) == 'turned camera' for x in new)})")
    was, now = presses(all_)
    same_ = presses(both(all_))
    print(f"the order of the lead for this round says that delivered runs above 10 N must not rise: {now - was:+d}. By the other wording of the judge, which decides nothing: {same_[1] - same_[0]:+d} among the runs that both deliver, +4 allowed, and "
          f"{sum(hard(x[3]) for x in new)} of {len(new)} newly delivered ones, one in five allowed")
    print("\nrequests, runs delivered more or fewer with look")
    for g in GROUPS:
        print(f"{g}: " + (", ".join(f"{n['task'][f'{k[0]} {k[1]}']} {k[0]} {k[1]} {v:+d}" for k, v in sorted(requests(by[g]).items(), key=lambda x: -x[1]) if v) or "none"))
    print("\nruns won and lost, candidate 8 -> look")
    won, lost = ([x for x in all_ if (x[2]["ok"], x[3]["ok"]) == y] for y in ((False, True), (True, False)))
    for word, some, side in (("won ", won, 2), ("LOST", lost, 3)):
        for x in some:
            print(f"  {word} {name(x[0], x[1])}: {x[side]['cause']}, {x[side]['first']}")
    print(f"  won {len(won)} (turned camera {sum(camera(x[1][2]) == 'turned camera' for x in won)}), lost {len(lost)} (turned camera {sum(camera(x[1][2]) == 'turned camera' for x in lost)}) of {len(all_)}")
    print("presses that change sides, delivered and above 10 N")
    for robot, k, a, b in all_:
        if hard(a) != hard(b):
            tell = lambda r: f"{r['press']:.1f} N{'' if r['ok'] else ' not delivered'} {r['where'][0]}"
            print(f"  {'above' if hard(b) else 'no longer above'}: {name(robot, k)}: {tell(a)} -> {tell(b)}")
    acted = Counter(task(x) for x in all_ if x[3]["anew"])
    print(f"\nthe part that is new since round 9 (Anew) reckoned in {sum(acted.values())} of {len(all_)} runs of look: {', '.join(f'{t} {v}' for t, v in sorted(acted.items())) or 'none'}")
    pair = both(all_)
    if pair:
        print(f"where both deliver, {len(pair)} runs, look makes them {sum(b['end_s'] - a['end_s'] for *_, a, b in pair) / len(pair):+.1f} s longer")
    for arm in ARMS:
        steps = sorted(((r["step_ms"], name(robot, k)) for robot in ROBOTS for k, r in z[robot, arm].items()), reverse=True)
        print(f"{SAYS[arm]}: longest step {steps[0][0]:.0f} ms, wall time of this computer ({steps[0][1]}), in the middle {steps[len(steps) // 2][0]:.0f}, where a look is charged 2,000")
    ran = [(w, k, r) for w, some in z.items() for k, r in some.items() if r["path"]]
    odd = [name(w[0], k) for w, k, r in ran if r["path"] != n["path"][f"{k[0]} {k[1]}"][w[0]]]
    print(f"the program that ran is the one that was planned before the draw in {len(ran) - len(odd)} of {len(ran)} runs" + f". NOT in {', '.join(sorted({*odd}))}" * bool(odd))
    for word, key in (("broken programs", "broke"), ("jobs without a result after two tries, counted against look", "lost"), ("refused", "refusal")):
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
    counted = judge(z, n["group"])
    stays, told = all(good for _, good, _ in counted), bars(counted)
    print("\nTHE BARS, word for word, and what was counted")
    for k, x in PLAN["bars"].items():
        print(f"{x}\n  {k} {told[k]}")
    print(PLAN["together"], PLAN["no_bar"], PLAN["decides"], sep="\n")
    print(f"Before the draw. {PLAN['bar_D']}\n  {'met' if known('before').get('met') else 'NOT WRITTEN DOWN'}, plant/jobs/r10/before.json")
    more = {}
    if any(r["broke"] for w, x in z.items() if w[1] != STEP for r in x.values()):
        second = judge(as_if(z), n["group"])
        more = dict(as_if_these_had_delivered=dict(stays=all(good for _, good, _ in second), bars=bars(second)))
        print("once more as if the broken programs of candidate 8 had delivered, which decides nothing:\n" + "\n".join(f"  {k} {x}" for k, x in bars(second).items()))
    state = "rehearsal" if step != STEP else "stays" if stays else "out"
    print(f"{step}: " + (f"a rehearsal on used requests. No bar is decided here (they would be {'met' if stays else 'missed'})" if step != STEP else f"STAYS, every bar is met. {PLAN['stays']}" if stays else f"OUT. {PLAN['missed']}"))
    if write:
        listed = lambda some: [[robot, *k] for robot, k, *_ in some]
        table = {f"{g} {robot} {c}": dict(runs=len(some), delivered=delivered(some), above_10N=presses(some)) for g in GROUPS for robot in ROBOTS for c in PLAN["jobs"][robot] for some in [[x for x in of(g, pairs(z), n["group"]) if x[0] == robot and x[1][2] == c]]}
        save(step, dict(n, batch=batch, commit=commit, state=state, bars=told, counts=table, won=listed(won), lost=listed(lost), newly_above_10N=listed([x for x in pairs(z) if hard(x[3]) and not hard(x[2])]),
                        no_longer_above_10N=listed([x for x in pairs(z) if hard(x[2]) and not hard(x[3])]), **more))
    return state


def note(step, *words_):
    z = known(step)
    if not z or not words_:
        raise ValueError("note STEP TEXT, for a step that has a file")
    save(step, dict(z, notes=[*z.get("notes", ()), " ".join(words_)]))


# --- bar D -----------------------------------------------------------------------------------------------
@lru_cache(None)
def stored(batch):
    """{(set, index): (parameters, task, whether the robot moved)} of a stored list. Read one by one: the gate has 200 MB. Nothing else of a run is looked at"""
    return {(x["params"]["set"], x["params"]["index"]): (x["params"], x["record"]["runs"][0]["request"]["task"], any(r["executed"] for r in x["record"]["runs"])) for x in lines(batch) if x["status"] == "done"}


def same(what):
    """[(stored batch, its parameters, the job)] by THE RULE FOR BAR D"""
    if what not in ("simple", "drawn", "step"):
        raise ValueError("same simple, drawn or step")
    here = stored(dict(simple=GATE[0], drawn=DRAWN, step=JUDGE)[what])
    there = {(p["set"], p["index"]) for _, _, p in same("simple")} if what == "drawn" else ()       # 12 different requests in all
    order = sorted((k for k, x in here.items() if x[2] and k not in there), key=lambda k: hashlib.sha256(f"round10|same|{k[0]}|{k[1]}".encode()).hexdigest())
    of_ = lambda *tasks: [k for k in order if here[k][1] in tasks]

    def first(count, *but):
        """The first so many of as many tasks"""
        seen = {}
        for k in order:
            if here[k][1] not in but:
                seen.setdefault(here[k][1], k)
        return [*seen.values()][:count]
    some = of_("handoff")[:4] + of_("shelf")[:1] + of_(*TWO)[:1] + first(2, "handoff", "shelf", *TWO) if what == "simple" else of_("handoff")[:1] + first(3, "handoff") if what == "drawn" else sorted(here)
    arm, out = ARMS["look" if what == "step" else "r8"], []
    for k in some:
        for name in GATE if what == "simple" else (DRAWN,) if what == "drawn" else (JUDGE,):
            p = stored(name)[k][0]
            job = dict({a: b for a, b in p.items() if a != "claim"}, **plain(arm))
            if text(job) != text({a: b for a, b in p.items() if a != "claim"}):
                raise ValueError(f"{name} {k} did not run with {SAYS['look' if what == 'step' else 'r8']} as it stands")
            out.append((name, p, job))
    return out


def compared(what, batch):
    """-> (counts, hand-overs that moved, what differs, commits) of one list against the stored runs"""
    count, handovers, lacks, commits, want = Counter(), set(), [], set(), same(what)
    for x in lines(batch):
        commits.add(x["commit"])
        if x["status"] != "done":
            raise ValueError(f"{batch}: {x['params']['set']} {x['params']['index']} has no result")
        trial8.checked(x, entry="bodies.trial:one" if what == "drawn" else "score.run:one", study=False)
        count["frames checked"] += sum("frames" in r["metrics"] for r in x["record"]["runs"] if trial8.looks(x["params"], r["request"]["task"]))
    new, old = same8.runs(batch, [now for *_, now in want]), {}
    for name in dict.fromkeys(x[0] for x in want):
        old.update(same8.runs(name, [was for there, was, _ in want if there == name]))
    for name, _, now in want:
        equal = 0
        for c in now["conditions"]:
            k = now["set"], now["index"], c
            odd = same8.differ(old[k], new[k]) if k in old and k in new else [("the run", k in old, k in new)]
            count["runs"] += 1
            equal += not odd
            if k in new:
                handovers |= {k[:2]} if new[k]["request"]["task"] == "handoff" and new[k]["executed"] else set()
                count["moved"] += new[k]["executed"]
                count["with sight"] += trial8.looks(now, new[k]["request"]["task"])
            if odd:
                lacks.append(f"{what} {name} {' '.join(map(str, k))}: {len(odd)} fields differ: " + "; ".join(f"{f} {x!r} -> {y!r}"[:200] for f, x, y in odd[:6]))
        count["equal"] += equal
        print(f"{what}, stored in {name}: {stored(name)[now['set'], now['index']][1]} {now['set']} {now['index']}, {equal} of {len(now['conditions'])} runs equal")
    return count, handovers, lacks, commits


def check(simple, drawn, step, off_, write=None):
    """Bar D. Exit 1 where a run differs, is missing, or has no whole check of its frames."""
    count, handovers, lacks, commits = Counter(), set(), [], set()
    for what, batch in (("simple", simple), ("drawn", drawn)):
        for total, part in zip((count, handovers, lacks, commits), compared(what, batch)):
            getattr(total, "extend" if total is lacks else "update")(part)
    there, _, other, ran = compared("step", step)
    commits |= ran | {x["commit"] for x in lines(off_)}
    print("\nround 6 with everything off")
    six = same8.check("off", off_, OFF) == 0
    met = six and not lacks and count["equal"] == count["runs"] and count["frames checked"] == count["with sight"] and len(handovers) >= HANDOVERS and len(commits) == 1
    asked = list(dict.fromkeys((p["set"], p["index"]) for what in ("simple", "drawn") for _, _, p in same(what)))
    print(f"\ncandidate 8 as it stands: {count['equal']} of {count['runs']} runs on {len(asked)} requests equal in every field, the robot moved in {count['moved']} of them, {len(handovers)} hand-overs that moved among them; frames checked in {count['frames checked']} of {count['with sight']} "
          f"runs with sight. {same7.uncompared()}. Commit {', '.join(sorted(commits))}", *lacks, sep="\n  ")
    print(f"the step as the judge ran it ({JUDGE}): {there['equal']} of {there['runs']} runs equal in every field", *other, sep="\n  ")
    print(f"{PLAN['bar_D']}\n  {'met' if met else 'MISSED'}")
    if write:
        save("before", dict({k: v for k, v in known("before").items() if k in ("traced", "lead")}, about="Bar D of plant/plan10.json, before the draw. Everything simulated", met=met, commit=sorted(commits), batches=[simple, drawn, step, off_], runs=count["runs"],
                            equal=count["equal"], moved=count["moved"], requests=[[*k] for k in asked], handovers_that_moved=sorted([*k] for k in handovers), frames_checked=count["frames checked"], with_sight=count["with sight"],
                            step_as_the_judge_ran_it=dict(equal=there["equal"], runs=there["runs"], requests=[[p["set"], p["index"]] for _, _, p in same("step")]),
                            round6_with_everything_off=dict(equal=six, requests=[[*k] for k in same8.drawn("off")[:OFF]], runs=sum(len(same8.job("off", *k)["conditions"]) for k in same8.drawn("off")[:OFF])), not_compared=same7.uncompared()))
    return int(not met or there["equal"] != there["runs"])


def lead(step, *words_):
    if step not in ("before", STEP) or step == STEP and "run" not in known(step):
        raise ValueError("lead before TEXT, or after the draw lead look TEXT")
    added(step, "lead", words_)


if __name__ == "__main__":
    what, *given = sys.argv[1:] or ["help"]
    lists = dict(order=lambda step, group: map(list, pool(step, group)), plans=planning, jobs=jobs, same=lambda name: [x[2] for x in same(name)])
    if what in lists:
        for job in lists[what](*given):
            print(json.dumps(job))
    elif what == "check":
        sys.exit(check(*given))
    elif what == "say":
        say()
        print(*words(), PLAN["expected"], sep="\n")
    elif what == "traced":
        added("before", "traced", given)
    elif what in ("choose", "read", "note", "lead"):
        dict(choose=choose, read=read, note=note, lead=lead)[what](*given)
    else:
        print(__doc__)
