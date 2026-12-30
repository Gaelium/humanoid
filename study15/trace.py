"""A scored run on any body and hand with a time stream beside it, study12.trace for the robot as drawn.

    python -m simq smoke --entry study15.trace:one --params '{... of bodies.trial:one, "watch": [phases]}'

World side: the controller gets nothing of it, and the verdicts are those of score.run.
"""
import bodies
from bodies import trial
from study12 import trace


def one(p):
    p = trial.designed(p)
    trial.allowed(p)
    with bodies.using(p.get("body", "outboard155"), p.get("hand", "broad")):
        return trace.one(p)
