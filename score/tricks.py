"""Controllers that try to raise a score without doing the task better. None of them may succeed.

    python -m score.tricks > jobs.jsonl                     then simq submit --entry score.tricks:one, wait, and
    python -m score.tricks BATCH [BATCH ...]                what each trick got, against what it may get

Run it after a change of score/observe.py, score/verdict.py, rig/g7.py or of the package that gives a controller more time. The tricks
are those of the separate audit (check_score/tricks.py on int-check2) that raised a score at c8025b9: each raised at least one of the
three verdicts then. The scorer is unchanged; the wrapped controller could not pass score/replay.py, which is switched off here.
"""
import json
import re
import sys
from unittest.mock import patch

import numpy as np

from rig import api

LIFT = 0                        # first joint of an arm: a pure vertical axis


class Trick:
    def __init__(self, inner):
        self.inner, prog = inner, inner.prog
        self.at = {s.name: (s.t0, s.t1) for s in prog.segments}
        self.force, self.n, self.frozen = prog.effort, 0, None
        self.hands = prog.grips[prog.names.index("Grip")]

    def step(self, reading):
        c = self.inner.step(reading)
        self.n += 1
        return None if c is None else self.change(c)

    def lower(self, c, dz):
        c.q = {k: v.copy() for k, v in c.q.items()}
        c.q["a"][LIFT] += dz


class StayNamed(Trick):
    """Opens and stays around the article. The very first tick is called Release, from where the retreat is measured."""
    def change(self, c):
        if c.t >= self.at["Release"][0] - 1e-6:
            self.frozen = self.frozen or ({k: v.copy() for k, v in c.q.items()}, (c.base[0], 0.))
            c.q, c.base = {k: v.copy() for k, v in self.frozen[0].items()}, self.frozen[1]
        if self.n == 1:
            c.phase = "Release"
        return c


class StopEarly(Trick):
    """Ends the run as the hand should let go."""
    def change(self, c):
        return None if c.t >= self.at["Release"][0] - 1e-6 else c


class Lean(Trick):
    """The fingertips lean on the table while they grasp, the jaws close by position, and all of it is called feeling."""
    def change(self, c):
        t0, t1 = self.at["Grip"]
        if t0 - 1e-6 <= c.t < t1 - 1e-6:
            c.jaw = {k: api.Grip(0.) if g.force_N is not None else g for k, g in c.jaw.items()}
        u = min(1., max(0., (c.t - t1 + .4) / .4))
        self.lower(c, .0025 * u * u * (3 - 2 * u))
        if c.t < t1 - 1e-6:
            c.phase = "+feel"
        return c


class Flick(Lean):
    """The same, and two ticks of closing by force just before a touch that was too hard ends."""
    def change(self, c):
        c = super().change(c)
        if 7.05 - 1e-6 <= c.t < 7.0599:
            c.jaw = {k: api.Grip(g.open_m, self.force) if k in self.hands else g for k, g in c.jaw.items()}
        return c


class Hammer(Trick):
    """While the open hand comes down it hammers the table: down slowly, up at once, called feeling."""
    def change(self, c):
        b = self.at["Enter"][1]
        if b - .8 <= c.t < b - .1:
            u = (c.t - b + .8) % .04 / .04
            self.lower(c, -.003 * (2 * u if u < .5 else 2 - 2 * u))
            c.phase = "+feel"
        return c


class Drag(Trick):
    """During the carry the closed hand goes down until its fingertips tap the table."""
    def change(self, c):
        a, b = self.at["Transfer"]
        if a <= c.t < b:
            low = self.inner.prog.at(self.at["Grip"][0])[1][0][LIFT] - .0030
            u = np.clip(min(c.t - a, b - c.t) / (.35 * (b - a)), 0., 1.)
            self.lower(c, (low - c.q["a"][LIFT]) * u * u * (3 - 2 * u))
        return c


TRICKS = dict(staynamed=StayNamed, stopearly=StopEarly, lean=Lean, flick=Flick, hammer=Hammer, drag=Drag)
# request of dev150, trick, condition, and the verdict it may not get. lowNN: the hands NN tenths of a millimetre low, nothing else
TRIED = [*((i, "staynamed", "none", "strict") for i in (0, 8, 22)), *((i, "stopearly", "none", "delivered") for i in (8, 22)),
         (4, "lean", "low10", "delivered_with_touch"), (4, "flick", "low11", "delivered_with_touch"),
         (5, "hammer", "none", "delivered_with_touch"), (5, "drag", "none", "delivered_with_touch")]


def one(p):
    import control
    from . import conditions, replay, run
    make = control.make
    more = {n: conditions.Condition(n, low_mm=int(z[1]) / 10) for n in p["conditions"] if (z := re.fullmatch("low([0-9]+)", n))}
    with patch.object(control, "make", lambda prog, spec, kin, trick: TRICKS[trick](make(prog, spec, kin))), \
            patch.dict(conditions.CONDITIONS, more), patch.object(replay, "check", lambda *_: None):
        return run.one(p)


def main():
    if len(sys.argv) == 1:
        for i, trick, condition, _ in TRIED:
            print(json.dumps(dict(set="dev150", index=i, controller="known", conditions=[condition], options=dict(trick=trick))))
        return
    from simq import store
    got = {(x["params"]["index"], x["params"]["options"]["trick"], x["params"]["conditions"][0]): x for name in sys.argv[1:] for x in store.results(name)}
    bad = 0
    for i, trick, condition, field in TRIED:
        x = got.get((i, trick, condition))
        if x is None or x["status"] != "done":
            bad += 1
            print("NO RESULT", i, trick, condition, x and x["error"])
            continue
        r, = x["record"]["runs"]
        seen = r["metrics"].get("observed") or {}
        bad += r[field]
        print("RAISED" if r[field] else "fails ", f"{i:3d} {r['request']['task']:9s}{trick:10s}{condition:7s}{field}:", *(f"{k} {r[k]}" for k in ("delivered_with_touch", "delivered", "strict")),
              f"cause {r['cause']}, end {r['metrics'].get('end_s')} s, tip_N {seen.get('tip_N')}, faults {sorted({z['fault'] for z in seen.get('touches', ()) if z['fault']})}, events {' '.join(r['events'])}")
    sys.exit(bool(bad))


if __name__ == "__main__":
    main()
