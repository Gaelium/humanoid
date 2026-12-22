"""The scored comparison: package 2's runner on any body.

    python -m simq submit --batch BATCH --track pkg6 --entry bodies.trial:one --jobs jobs.jsonl

Takes the parameters of ``score.run:one`` and returns its answer. outboard155 goes straight through. Any other body
is planned by ``planner.plan_case``, so a refusal carries its reason; room, errors, robot, controller and scoring stay
package 2's. Planner switches other than none are refused, because they were written for the reference body.
"""
import bodies

from . import model, planner


def one(p):
    from score import controllers, run
    body = p.get("body", "outboard155")
    if body == "outboard155":
        return run.one(p)

    def plan(case, room, options):
        if options:
            raise ValueError(f"No planner switches on {body}")
        prog, refusal, detail = planner.plan_case(case, room)
        if prog is not None and not model.SPEC[body]["dynamics"]:
            prog, refusal, detail = None, "other", dict(detail, no_dynamics=True)     # table.py stops on this
        return controllers.Plan(prog, refusal, believed=room, info=dict(body=detail))

    keep = controllers._plan
    controllers._plan = plan
    try:
        with bodies.using(body):
            return run.one(p)
    finally:
        controllers._plan = keep
