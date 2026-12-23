"""The scored comparison: package 2's runner on any body and hand.

    python -m simq submit --batch BATCH --track pkg6 --entry bodies.trial:one --jobs jobs.jsonl

Takes the parameters of ``score.run:one`` and returns its answer. outboard155 is planned as package 2 plans it. Any
other body goes through ``planner.plan_case``, so a refusal carries its reason; room, errors, robot, controller and
scoring stay package 2's. Planner switches are refused there, because they were written for the reference body.

Where package 2 plans in its closed process (score.controllers.WHERE), ``known`` and ``camera`` below run in there. Before
that they stand in for its ``_plan`` in this process.
"""
import bodies


def answer(case, room, options):
    """What score.controllers.Plan is made of: (program, refusal, believed room, info)."""
    from . import planner
    if options:
        raise ValueError(f"No planner switches on {case['design']}")
    prog, refusal, detail = planner.plan_case(case, room)
    return prog, refusal, room, dict(fast=detail.get("fast", "python: no skill"), body=detail)


def _closed(name, given, options):
    import controllers                          # package 2's file, under this name in its closed process
    controllers._plan = lambda case, room, options: controllers.Plan(*answer(case, room, options))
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
            controllers._plan = lambda case, room, options: controllers.Plan(*answer(case, room, options))
        with bodies.using(body, hand):
            return run.one(p)
    finally:
        controllers._plan = keep
        if hasattr(controllers, "WHERE"):
            controllers.WHERE.clear()
            controllers.WHERE.update(where)
