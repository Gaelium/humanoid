"""The scored comparison: package 2's runner on any body and hand.

    python -m simq submit --batch BATCH --track pkg6 --entry bodies.trial:one --jobs bodies/data/jobs/cmp_aharobot.jsonl
    python -m bodies.trial jobs           writes those lists again
    python -m bodies.trial paired --base BASE --batch BATCH       request by request against outboard155, once both have run
    python -m bodies.trial round4 aharobot > jobs.jsonl           the candidate of package 3 on another body, for the same entry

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
import json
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
    allowed(p)
    body, where = p.get("body", "outboard155"), dict(controllers.WHERE)
    try:
        if body != "outboard155":
            controllers.WHERE.update({k: f"bodies.trial:{k}" for k in ("known", "camera")})
        with bodies.using(body, p.get("hand", "broad")):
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
    ap.add_argument("what", choices=("jobs", "paired", "round4"))
    ap.add_argument("body", nargs="?", choices=SWITCHED)
    ap.add_argument("--base", default="base02")
    ap.add_argument("--batch", action="append", default=[])
    a = ap.parse_args()
    from .model import DATA
    if (a.what == "round4") != bool(a.body):
        ap.error("round4 needs a body, and nothing else takes one")
    if a.what == "round4":
        for j in round4(a.body):
            print(json.dumps(j))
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
