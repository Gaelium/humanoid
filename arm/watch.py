"""How good the arm's own watches are: how often they stop a good try, and how fast they notice what goes wrong quietly.

    python -m simq submit --track pkg4 --batch NAME --entry arm.watch:job --jobs FILE

"good": tries on mock arms without any fault. A stop there is needless. With "trace" the readings are kept, so that a rule can be tried on them.
"""
import json
import os
from pathlib import Path

import numpy as np

from . import predict, robot, setup, trial
from .robot import TAG

HARD = {                    # arms worse than the forecast believes in: each differs in one thing from what predict.draw gives
    "slippery": dict(mu_scale=.5), "late": dict(delay_ms=130., load_noise=.05), "stiff": dict(friction_scale=3.5),
}


class Trace:
    """Around a controller: keeps every reading beside the goals that the arm had then."""

    def __init__(self, inner, arm):
        self.inner, self.arm, self.rows, self.phases = inner, arm, [], []

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def step(self, r):
        c = self.inner.step(r)
        if c is not None:
            a = self.arm
            goal = a.goal if a.state == "enabled" and a.writes else np.zeros(7)
            self.rows.append([r.t, r.age, r.fresh, *a.raw, *r.load[TAG], r.jaw_load[TAG], r.jaw[TAG], *goal, *a.trim])
            self.phases.append(c.phase)
        return c

    def after(self, arm, bridge):
        pass


def job(p):
    """simq entry. p: object, arms, tries of each, hard: name in HARD or null, trace: keep the readings"""
    good, _ = trial.tests(p["object"], robot.spec_for(setup.mock_config()), "stock")
    out = []
    for arm in p["arms"]:
        condition = dict(predict.draw(predict.ASSUMED, arm), **HARD.get(p.get("hard"), {}))
        pick = np.random.default_rng([arm, 78]).permutation(len(good))[:p["tries"]]
        for i, k in enumerate(pick):
            kept = []
            r = trial.run(good[k], setup.mock_config(), condition, 1000 * arm + i, arm=arm, name="arm-watch", index=i, options=predict.OPTIONS.get(p["object"], {}),
                          wrap=lambda c, a, b: kept.append(Trace(c, a)) or kept[0])
            row = dict(arm=arm, i=i, test=good[k], condition=condition, worked=r["delivered"], stop=r["metrics"].get("stop"), detail=r["metrics"].get("detail"), outcome=r["metrics"].get("outcome"), phase=r["metrics"].get("phase"), seconds=r["duration_s"])
            if p.get("trace") and kept:
                file = Path(os.environ["SIMQ_OUT"]) / f"{p['object']}-{p.get('hard') or 'plain'}-{arm}-{i}.npz"
                np.savez_compressed(file, rows=np.array(kept[0].rows, float), phases=np.array(kept[0].phases))
                row["trace"] = str(file)
            out.append(row)
    return dict(p, rows=json.loads(json.dumps(out)), needless=sum(r["stop"] != "done" for r in out), of=len(out))
