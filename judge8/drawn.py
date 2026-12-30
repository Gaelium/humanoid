"""The option sight on another robot: study17/sight.py inside of what bodies/trial.py sets up. Everything simulated."""
import bodies
from bodies import trial
from study17 import sight


def one(p):
    trial.allowed(p)
    with bodies.using(p.get("body", "outboard155"), p.get("hand", "broad")), trial.redrawn(p):
        return sight.one(p)
