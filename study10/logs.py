"""One stored run once more, with what its controller noted even where it stopped itself. A run that ends with a reason of the controller (metrics.stopped) sends no log, so the record doesn't show what sight, feel or
edge had found before it. For finding causes only: a study, never a score.

    python -m simq smoke --entry study10.logs:one --params '{...as for score.run:one, "watch": ["Enter", "Grip"]}'

runs[n]["trace"] is that of study10/trace.py. "logs" holds by condition the log of a second controller in this process, which is given the program and the very readings of the run (score/closed.py keeps them), and why it stopped.
"""
import pickle
from unittest.mock import patch

import control
from rig import api
from score import closed, inside

from . import trace


def again(x):
    """x: score.closed.Player of a finished run"""
    prog, spec, kin = inside.unpack(x.given)
    ctl, why = control.make(prog, spec, kin, **x.options), None
    try:
        for b in x.readings:
            if ctl.step(pickle.loads(b)) is None:
                break
    except api.Stopped as stop:
        why = str(stop)
    return dict(log=inside.plain(ctl.log), why=why)


def one(p):
    kept, check = [], closed.Closed.check

    def checked(box, runs):
        kept.extend(runs)
        return check(box, runs)
    with patch.object(closed.Closed, "check", checked):
        out = trace.one(dict(p, study=True))
    out["logs"] = {x.name: again(x) for x in kept if x.how != "D"}
    return out
