"""The entry of the judge's list with sight on the robot as drawn. Since 30 December 2026 the scored robot gives the further frame itself (plant/frames.py), so this is bodies.trial:one. Everything simulated."""
from study17 import sight


def one(p):
    from bodies import trial
    return trial.one(sight.renewed(p))
