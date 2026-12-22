"""The scored comparison: package 2's runner on any body and hand.

    python -m simq submit --batch BATCH --track pkg6 --entry bodies.trial:one --jobs jobs.jsonl

Takes the parameters of ``score.run:one`` and returns its answer. outboard155 is planned as package 2 plans it. Any
other body goes through ``planner.plan_case``, so a refusal carries its reason; room, errors, robot, controller and
scoring stay package 2's. Planner switches are refused there, because they were written for the reference body.
"""
import bodies

from . import planner


def one(p):
    from score import controllers, run
    body, hand = p.get("body", "outboard155"), p.get("hand", "broad")

    def plan(case, room, options):
        if options:
            raise ValueError(f"No planner switches on {body}")
        prog, refusal, detail = planner.plan_case(case, room)
        return controllers.Plan(prog, refusal, believed=room, info=dict(body=detail))

    keep = controllers._plan
    try:
        if body != "outboard155":
            controllers._plan = plan
        with bodies.using(body, hand):
            return run.one(p)
    finally:
        controllers._plan = keep
