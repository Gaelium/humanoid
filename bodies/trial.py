"""The scored comparison: package 2's runner on any body and hand.

    python -m simq submit --batch BATCH --track pkg6 --entry bodies.trial:one --jobs bodies/data/jobs/cmp_aharobot.jsonl
    python -m bodies.trial jobs           writes those lists again
    python -m bodies.trial paired --base BASE --batch BATCH       request by request against outboard155, once both have run

Both sides are judged by one rule for hard hits, and the output says by which: a run without a list of its hits, made before 23 December 2026, 13:00
UTC, takes that rule from both. So base02 stays the base for the lists p6-cmp and p6-screen-f, which ran before it. base03 is for later ones.

Takes the parameters of ``score.run:one`` and returns its answer. outboard155 is planned as package 2 plans it. Any
other body goes through ``planner.plan_case``, so a refusal carries its reason; room, errors, robot, controller and
scoring stay package 2's. Planner switches (score/controllers.py) were written for the arm of the reference body. outboard155_flat has that arm, the same
joints and links under a flatter forearm, and every switch asks the model of the body for its shape: there they are allowed, planned by package 2's own function. The
other bodies have arms of their own, and refuse them.

Where package 2 plans in its closed process (score.controllers.WHERE), ``known`` and ``camera`` below run in there. Before
that they stand in for its ``_plan`` in this process.

Two bodies carry the same camera as outboard155 on their own head (eye_m in data/bodies.json). The estimate of ``camera`` was fitted
to frames from the right post of outboard155, so that column judges the software on this body as much as the body.
"""
import argparse
import json
from collections import Counter

import bodies

CONDITIONS = ("none", "tuned", "mid", "firstbuild")
LISTS = ("outboard155_flat", "aharobot", "xlerobot", "aharobot_66hz", "aharobot_own", "xlerobot_30hz")        # the last three are switches, bodies/own.py


def jobs(body, controllers=("known", "camera"), count=150):
    """One job per request and controller, with the parameters of base02 and the name of the body."""
    return [dict(body=body, conditions=list(CONDITIONS), controller=c, index=k, set="dev150") for c in controllers for k in range(count)]


def answer(case, room, options, usual=None, think_s=0.):
    """What score.controllers.Plan is made of: (program, refusal, believed room, info). ``usual``: package 2's planner, for a job with planner switches. ``think_s``: what a switch of
    seeing took, so a job with one has it."""
    from . import model, planner
    if (options or think_s) and (usual is None or model.SPEC[case["design"]]["build"] != "flat"):
        raise ValueError(f"No planner switches on {case['design']}")
    if options or think_s:
        plan = usual(case, room, options, think_s)
        refusal, detail = plan.refusal, {}
        if plan.prog is not None:               # as in planner.plan_case: a plan that the drives can't hold still is none
            from fable.world import World
            detail["load"] = load = planner.holding(World(plan.prog.c), plan.prog)
            refusal = None if load["ratio"] <= 1. else "payload_over_limit"
        return plan.prog if refusal is None else None, refusal, plan.believed, dict(plan.info, body=detail)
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
    body, hand = p.get("body", "outboard155"), p.get("hand", "broad")
    keep, where = controllers._plan, dict(getattr(controllers, "WHERE", {}))
    try:
        if body == "outboard155":
            pass
        elif hasattr(controllers, "WHERE"):
            controllers.WHERE.update({k: f"bodies.trial:{k}" for k in ("known", "camera")})
        else:
            controllers._plan = lambda case, room, options, think_s=0.: controllers.Plan(*answer(case, room, options, keep, think_s))
        with bodies.using(body, hand):
            return run.one(p)
    finally:
        controllers._plan = keep
        if hasattr(controllers, "WHERE"):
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
    """{(body, controller, condition, rooms): counts} over the requests both have, with touch: both, only one of them, neither. By one rule for hard hits."""
    base, (other,), _ = one_rule(base, [other])

    def table(records):
        out = {}
        for r in records:
            q = r["request"]
            if r["stepper"] != "c":
                raise ValueError(f"{r['body']} request {q['index']} ran on the stepper {r['stepper']}")
            if r["options"]:
                raise ValueError("The comparison has every option off")
            key = r["body"], r["controller"], r["condition"]["name"], q["set"], q["index"]
            if key in out:
                raise ValueError(f"Two results for {key}")
            out[key] = r["delivered_with_touch"], q["familiar"], q["salt"], q["seed"]
        return out
    first, out = table(base), {}
    if {k[0] for k in first} != {"outboard155"}:
        raise ValueError("The base batch must hold outboard155 and nothing else")
    for key, (won, familiar, *drawn) in table(other).items():
        was = first.get(("outboard155", *key[1:]))
        z = out.setdefault((*key[:3], "familiar" if familiar else "unfamiliar"), Counter())
        if was is None:
            z["not in base"] += 1
            continue
        if list(was[2:]) != drawn:
            raise ValueError(f"Request {key[-1]} drew other hidden errors in the two batches")
        z["n"] += 1
        z[{(1, 1): "both", (1, 0): "only outboard155", (0, 1): "only this body", (0, 0): "neither"}[bool(was[0]), bool(won)]] += 1
    return {k: dict(v) for k, v in out.items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("jobs", "paired"))
    ap.add_argument("--base", default="base02")
    ap.add_argument("--batch", action="append", default=[])
    a = ap.parse_args()
    from .model import DATA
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
