"""The scored comparison: package 2's runner on any body and hand.

    python -m simq submit --batch BATCH --track pkg6 --entry bodies.trial:one --jobs bodies/data/jobs/cmp_aharobot.jsonl
    python -m bodies.trial jobs           writes those lists again
    python -m bodies.trial paired --base BASE --batch BATCH       request by request against outboard155, once both have run
    python -m bodies.trial round4 aharobot > jobs.jsonl           the candidate of package 3 on another body, for the same entry
    python -m bodies.trial design > jobs.jsonl          the robot as its drawings say ("design": bodies.DESIGNS), candidate of package 3, both controllers, first 60 of dev150, none and firstbuild
    python -m bodies.trial table BATCH [BATCH ...]      score.table, and under it what the simulation of the drawn wrist leaves out (bodies.LEFT_OUT). For every count of the robot as drawn
    python -m bodies.trial used                         writes data/fresh.json: every public request that a job of the queue, of any track, or attempts.jsonl names
    python -m bodies.trial fresh design|common          30 requests that nobody used, firstbuild, both controllers: the robot as drawn, or outboard155 with the common hand and the wrist of 92 g

THE RULE OF THE DRAW, written down on 28 December 2026 before any of these requests was drawn, planned or run. From the public sets homesthree (from index 60 on), homesfour and homesfive drop every request in
data/fresh.json. Order the rest of each of the 15 tasks by sha256("design|SET|INDEX") and take the first in a familiar room (cells same and item) and the first in an unfamiliar one (room and both). Where a task
has none left of one kind, take the second of the other and say so. Nothing about a room, a program or a result goes into it. A request that is refused or fails for another reason stays in.

Both sides are judged by one rule for hard hits, and the output says by which: a run without a list of its hits, made before 23 December 2026, 13:00
UTC, takes that rule from both. So base02 stays the base for the lists p6-cmp and p6-screen-f, which ran before it. base03 is for later ones.

Takes the parameters of ``score.run:one`` and returns its answer. outboard155 is planned as package 2 plans it. Any
other body goes through ``planner.plan_case``, so a refusal carries its reason; room, errors, robot, controller and
scoring stay package 2's. ``known`` and ``camera`` below run in package 2's closed process (score.controllers.WHERE).

Planner switches (score/controllers.py) were written for the arm of the reference body. outboard155_flat has that arm, the same joints and links under a
flatter forearm, and every switch asks the model of the body for its shape: there all of them are allowed, with both controllers. On aharobot only those of SWITCHES
are, with the exact room. The planning step is then that of score/controllers.py, the same as on outboard155, with the arm and the model of the body under it; a
program that a joint can't hold up standing still is refused as on every other body, and a request without a program says no_path without a finer reason. Everywhere
else a switch stops the job. The candidate itself stands in plant/candidate.py and nowhere here: ``round4`` takes its jobs from there and changes the body and the
conditions. What each switch and option means on another body, and which were tuned on outboard155 alone, stands in data/decision.json (round4, options).

Two bodies carry the same camera as outboard155 on their own head (eye_m in data/bodies.json). The estimate of ``camera`` was fitted
to frames from the right post of outboard155, so that column judges the software on this body as much as the body.
"""
import argparse
import contextlib
import json
import sys
from collections import Counter

import bodies

CONDITIONS = ("none", "tuned", "mid", "firstbuild")
LISTS = ("outboard155_flat", "aharobot", "xlerobot", "aharobot_66hz", "aharobot_own", "xlerobot_30hz", "xlerobot_light")        # the last four are switches, bodies/own.py
SWITCHES, SWITCHED = ("roomy", "wide", "land", "ample", "edge"), ("aharobot", "outboard155_flat")       # planner switches of package 3, and the bodies on which they may be on


def jobs(body, controllers=("known", "camera"), count=150):
    """One job per request and controller, with the parameters of base02 and the name of the body."""
    return [dict(body=body, conditions=list(CONDITIONS), controller=c, index=k, set="dev150") for c in controllers for k in range(count)]


def round4(body, count=150):
    """The candidate of package 3 (plant/candidate.py) on another body: its own jobs for the exact room, with the body and the conditions of this comparison."""
    from plant import candidate
    return [dict(j, body=body, conditions=list(CONDITIONS)) for j in candidate.jobs("dev150", indices=range(count)) if j["controller"] == "known"]


CHECKED = ("none", "firstbuild")          # conditions of the lists of a design
FRESH = "fresh.json"


def designed(p):
    """The parameters of a job with the word that names a whole robot (bodies.DESIGNS) spelled out. The record then holds body, hand and wrist and needs no list to be read."""
    name = p.get("design")
    if name is None:
        return p
    if name not in bodies.DESIGNS or {"body", "hand", "wrist"} & set(p):
        raise ValueError(f"design is one of {', '.join(bodies.DESIGNS)} and stands alone, without body, hand or wrist: {name}")
    return dict({k: v for k, v in p.items() if k != "design"}, **bodies.DESIGNS[name])


def design(count=60, name="drawn"):
    """The candidate of package 3 on the robot as drawn. Body, hand and wrist are spelled out: score.table files a job without a result by its parameters, and with the word alone it would
    count as a failure of the common robot. The lists of 4d71d56 have the word; every job of them has a result."""
    from plant import candidate
    return [designed(dict(j, design=name, conditions=list(CHECKED))) for j in candidate.jobs("dev150", indices=range(count))]


def named(x, sets):
    """Every (set, index) that the parameters of a job name, however deep. Beside plant.unseen.named it reads lists of indices, as in lists that only plan."""
    if isinstance(x, dict):
        name, many = x.get("set") or x.get("block"), x.get("indices")
        if isinstance(name, str) and name in sets:
            yield from ((name, i) for i in ([x.get("index")] + (many if isinstance(many, list) else [])) if isinstance(i, int))
        for v in x.values():
            yield from named(v, sets)
    elif isinstance(x, list):
        for v in x:
            yield from named(v, sets)


def used():
    """{set: indices} of the public requests that somebody used, as plant.unseen.used counts them, and those of lists of indices. Asks the queue, read only."""
    from plant import unseen
    from simq import store
    found = {k: set(v) for k, v in unseen.used().items()}
    with store.connect() as db:
        for params, in db.execute("SELECT params FROM jobs WHERE params LIKE '%homes%'"):
            for name, index in named(json.loads(params), found):
                found[name].add(index)
    return {k: sorted(v) for k, v in found.items()}


def drawn(gone):
    """[(set, index), ...], two of each task, by THE RULE OF THE DRAW. ``gone``: what ``used`` said when the list was made."""
    import hashlib
    from fable import g7
    from plant import unseen
    from robot.home_layout import FULL
    from score.sets import G7
    pool = {}
    for name in unseen.SETS:
        for r in g7.requests(blocks=[G7.index(name)]):
            if r["index"] >= unseen.FROM.get(name, 0) and r["index"] not in gone[name]:
                pool.setdefault((r["task"], r["cell"] in ("same", "item")), []).append((hashlib.sha256(f"design|{name}|{r['index']}".encode()).hexdigest(), name, r["index"]))
    out = []
    for task in dict.fromkeys(FULL):
        near, far = (sorted(pool.get((task, home), [])) for home in (True, False))
        first = near[:1] + far[:1]
        out += (first + near[len(near[:1]):] + far[len(far[:1]):])[:2]
    return [x[1:] for x in out]


def fresh(side, name="drawn"):
    """The candidate of package 3 as a first build on the requests of the draw, on the robot as drawn or on the common one."""
    from plant import candidate
    from .model import DATA
    more = dict(design=bodies.DESIGNS[name], common={})[side]
    for where, index in drawn(json.loads((DATA / FRESH).read_text())["used"]):
        for controller, given in candidate.SIDES["candidate"].items():
            yield dict(set=where, index=index, controller=controller, conditions=["firstbuild"], contacts="all", **given, **more)


def left_out(runs):
    """What stands under every count with the drawn wrist: lines, none for a list without it."""
    n = sum((r["options"].get("wrist") or {}).get("mass") == "drawn" for r in runs)
    return [f"LEFT OUT of the {n} runs with the drawn wrist. Nothing of it is built, and all of this makes a real one worse:", *(f"  {x}" for x in bodies.LEFT_OUT)] if n else []


@contextlib.contextmanager
def redrawn(p):
    """"draw": N in a job gives the same request other hidden errors, tolerances and noise, N of 1 and more. It answers how often a program fails, where one draw says only whether it did. Such a run
    is a study and in no headline; its record has another salt."""
    n = p.get("draw", 0)
    if not n:
        yield
        return
    if p.get("study") is not True or not isinstance(n, int) or n < 1:
        raise ValueError("draw is a whole number from 1 on, and such a job says study: true")
    from score import sets
    own = sets.salt
    sets.salt = lambda *given, **more: f"{own(*given, **more)}|draw {n}"
    try:
        yield
    finally:
        sets.salt = own


def may(body, controller, switches):
    """Planner switches on another body: all of them on a flat one, those of SWITCHES with the exact room on the others of SWITCHED."""
    from . import model
    return model.SPEC.get(body, {}).get("build") == "flat" or body in SWITCHED and controller == "known" and set(switches) <= set(SWITCHES)


def allowed(p):
    """Stops a job with planner switches that nobody has looked at on this body. Without this the planner would raise, and the run would count as a failure of the body."""
    body, on = p.get("body", "outboard155"), p.get("planner") or {}
    if on and body != "outboard155" and not may(body, p["controller"], on):
        raise ValueError(f"Planner switches {sorted(on)} with {p['controller']} on {body}: any on a flat body, and only {', '.join(SWITCHES)}, with known, on {' and '.join(SWITCHED)}")


def answer(case, room, options, usual=None, think_s=0.):
    """What score.controllers.Plan is made of: (program, refusal, believed room, info). ``usual``: score.controllers._plan, which knows the switches. ``think_s``: what a switch of
    seeing took, so only a job of the camera has it."""
    from . import planner
    if options or think_s:
        if usual is None or not may(case["design"], "camera" if think_s else "known", options):
            raise ValueError(f"No planner switches on {case['design']}")
        plan = usual(case, room, options, think_s)
        prog, refusal, detail = plan.prog, plan.refusal, {}
        if prog is not None:                    # as in planner.plan_case: a plan that the drives can't hold still is none
            detail["load"] = planner.standing(case, room, prog)
            if detail["load"]["ratio"] > 1.:
                prog, refusal = None, "payload_over_limit"
        return prog, refusal, plan.believed, dict(plan.info, body=detail)
    prog, refusal, detail = planner.plan_case(case, room)
    return prog, refusal, room, dict(fast=detail.get("fast", "python: no skill"), body=detail)


def _closed(name, given, options):
    import controllers                          # package 2's file, under this name in its closed process
    usual = controllers._plan
    controllers._plan = lambda case, room, options, think_s=0.: controllers.Plan(*answer(case, room, options, usual, think_s))
    p = getattr(controllers, name)(*given, **options)
    return p.prog, p.refusal, p.believed, p.info


def known(*given, **options):
    return _closed("known", given, options)


def camera(*given, **options):
    return _closed("camera", given, options)


def one(p):
    from score import controllers, run
    p = designed(p)
    allowed(p)
    body, where = p.get("body", "outboard155"), dict(controllers.WHERE)
    try:
        if body != "outboard155":
            controllers.WHERE.update({k: f"bodies.trial:{k}" for k in ("known", "camera")})
        with bodies.using(body, p.get("hand", "broad")), redrawn(p):
            return run.one(p)
    finally:
        controllers.WHERE.clear()
        controllers.WHERE.update(where)


def one_rule(base, others):
    """The base and the other batches by one rule for hard hits. As in score.compare the runs that both sides have decide, for the whole
    call. -> (base, others, a sentence that says by which)"""
    from . import table
    key = lambda r: (r["controller"], r["condition"]["name"], r["request"]["set"], r["request"]["index"])
    both, sides = {key(r) for r in base} & {key(r) for rs in others for r in rs}, [base, *others]
    runs, rule = table.one_rule([r for rs in sides for r in rs], [r for rs in sides for r in rs if key(r) in both])
    runs = iter(runs)
    base, *others = [[next(runs) for _ in rs] for rs in sides]
    return base, others, rule


def paired(base, other):
    """{(body, controller, condition, rooms): counts} over the requests both have, with touch: both, only one of them, neither. By one rule for hard hits. Both sides
    need the same options, the planner switches included."""
    base, (other,), _ = one_rule(base, [other])

    def table(records):
        out = {}
        for r in records:
            q = r["request"]
            if r["stepper"] != "c":
                raise ValueError(f"{r['body']} request {q['index']} ran on the stepper {r['stepper']}")
            key = r["body"], r["controller"], r["condition"]["name"], q["set"], q["index"]
            if key in out:
                raise ValueError(f"Two results for {key}")
            out[key] = r["delivered_with_touch"], q["familiar"], r["options"], q["salt"], q["seed"]
        return out
    first, out = table(base), {}
    if {k[0] for k in first} != {"outboard155"}:
        raise ValueError("The base batch must hold outboard155 and nothing else")
    for key, (won, familiar, options, *drawn) in table(other).items():
        was = first.get(("outboard155", *key[1:]))
        z = out.setdefault((*key[:3], "familiar" if familiar else "unfamiliar"), Counter())
        if was is None:
            z["not in base"] += 1
            continue
        if was[2] != options:
            raise ValueError(f"Request {key[-1]} ran with other options in the two batches: {was[2]} and {options}")
        if list(was[3:]) != drawn:
            raise ValueError(f"Request {key[-1]} drew other hidden errors in the two batches")
        z["n"] += 1
        z[{(1, 1): "both", (1, 0): "only outboard155", (0, 1): "only this body", (0, 0): "neither"}[bool(was[0]), bool(won)]] += 1
    return {k: dict(v) for k, v in out.items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    if sys.argv[1:2] == ["table"]:
        from score import table
        batches, sys.argv[1:2] = sys.argv[2:], ["--allow", "study"]
        table.main()                            # it refuses with a sentence what is no list of results
        print("\n".join(["", *left_out(table.load(batches, ("study",))[0])]))
        return
    ap.add_argument("what", choices=("jobs", "paired", "round4", "design", "used", "fresh"))
    ap.add_argument("body", nargs="?", choices=(*SWITCHED, "design", "common"), help="of round4 a body, of fresh a side")
    ap.add_argument("--base", default="base02")
    ap.add_argument("--batch", action="append", default=[])
    a = ap.parse_args()
    from .model import DATA
    if a.body not in dict(round4=SWITCHED, fresh=("design", "common")).get(a.what, (None,)):
        ap.error("round4 needs a body and fresh a side, and nothing else takes one")
    if a.what in ("round4", "design", "fresh"):
        for j in dict(round4=round4, fresh=fresh).get(a.what, lambda _: design())(a.body):
            print(json.dumps(j))
        return
    if a.what == "used":
        rows = ",\n".join(f'  {json.dumps(k)}: {json.dumps(v)}' for k, v in used().items())
        (DATA / FRESH).write_text('{\n "about": "Public requests that a job of the queue, of any track, or attempts.jsonl named when this was written: python -m bodies.trial used. The draw leaves them out.",\n "used": {\n' + rows + '\n }\n}\n')
        return
    if a.what == "jobs":
        (DATA / "jobs").mkdir(exist_ok=True)
        for body in LISTS:
            (DATA / "jobs" / f"cmp_{body}.jsonl").write_text("".join(json.dumps(j) + "\n" for j in jobs(body)))
        return
    from simq import store
    from .table import runs
    read = lambda batch: list(runs(map(json.dumps, store.results(batch))))
    base, others, rule = one_rule(read(a.base), [read(batch) for batch in a.batch])
    print(rule)
    for other in others:
        for key, z in sorted(paired(base, other).items()):
            print(*key, " ".join(f"{k}: {v}" for k, v in z.items()))


if __name__ == "__main__":
    main()
