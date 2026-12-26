"""Counts tries on made-up arms, one thing changed at a time.

    python -m study_servo.run local FILE.jsonl OUT.jsonl        here, one try after the other; goes on where it stopped
    python -m simq submit --track pkg4 --entry study_servo.run:job --jobs FILE.jsonl ...

A job: object, arms (seeds of arm.predict.draw), tries (numbers of the 20 frozen tries), changes (names of CHANGES), options (of arm.player). Every try has the seed that the forecast gives it, so
"base" with the forecast's arms and options repeats the forecast's own tries.
"""
import json
from pathlib import Path
import sys

import numpy as np

from arm import predict, setup, trial
from . import probe

NONE = dict(pos_mm=0., low_mm=0., zero_mrad=0., play_mrad=0., mu_scale=1., delay_ms=0., load_noise=.008, friction_scale=1., jaw_zero_mrad=0., roll_mrad=0., read_ms=18.)
CHANGES = {                 # what replaces the drawn values of an arm
    "base": {}, "older servo": dict(gain=0.), "no error": dict(NONE, gain=0.), "no error, P 16": dict(NONE, gain=16., big_Nm=14., gear_load=.2, gear_mrad=4.), "no error, P 32": dict(NONE, gain=32., big_Nm=14., gear_load=.2, gear_mrad=4.),
    "P 16": dict(gain=16.), "P 32": dict(gain=32.), "no friction": dict(friction_scale=0., gear_load=0.), "friction 1, no load part": dict(friction_scale=1., gear_load=0.), "half friction": dict(friction_scale=.5),
    "no gear play": dict(gear_mrad=0.), "no hidden play": dict(play_mrad=0.), "no play": dict(gear_mrad=0., play_mrad=0.), "no delay": dict(delay_ms=0.), "quiet loads": dict(load_noise=.005),
    "calibrated": dict(zero_mrad=0., roll_mrad=0., jaw_zero_mrad=0.), "no roll error": dict(roll_mrad=0.), "no zero error": dict(zero_mrad=0.), "placed exactly": dict(pos_mm=0., low_mm=0.), "fast reading": dict(read_ms=5.),
    "big 9.3": dict(big_Nm=9.3), "big 20.6": dict(big_Nm=20.6), "grip as believed": dict(mu_scale=1.)}


def short(o, arm, i, change, options, r, e):
    m = r["metrics"]
    out = dict(object=o, arm=arm, i=i, change=change, options=options, worked=r["delivered"], clean=r["strict"], cause=r["cause"], event=(r["events"] or [None])[0], refusal=r["refusal"])
    if e is None:
        return out
    k = {n: m.get(n) for n in ("lift_mm", "off_mm", "lean_deg", "higher_mm", "crept_mm", "hand_off", "table_N", "touch_N", "stop", "detail", "outcome", "phase", "felt_mm")}
    return dict(out, **k, seconds=round(r["duration_s"], 2), at={p: x for p, x in e.at.items() if p.split(" (")[0] in probe.KEEP}, peak={p: np.round(x, 3).tolist() for p, x in e.peak.items()}, more=getattr(e.c, "notes", None))


def tries(p, done=()):
    config, tests = setup.mock_config(), predict.frozen(p["object"])[0]
    options = p.get("options", predict.OPTIONS.get(p["object"], {}))
    for change in p.get("changes", ["base"]):
        for a in p["arms"]:
            for i in p["tries"]:
                if (p["object"], a, i, change, json.dumps(options, sort_keys=True)) in done:
                    continue
                c = dict(predict.draw(predict.ASSUMED, a), **CHANGES[change], **p.get("condition", {}))
                r, e = probe.one(tests[i], config, c, 1000 * a + i, a, options)
                yield short(p["object"], a, i, change, options, r, e)


def job(p):
    """simq entry"""
    return dict(p, rows=list(tries(p)), code=trial.plays_hash(), commit=trial.commit())


def main():
    _, do, jobs, out = sys.argv
    if do != "local":
        raise SystemExit(__doc__)
    out = Path(out)
    old = [json.loads(s) for s in out.read_text().splitlines()] if out.exists() else []
    done = {(r["object"], r["arm"], r["i"], r["change"], json.dumps(r["options"], sort_keys=True)) for r in old}
    with open(out, "a") as f:
        for p in map(json.loads, Path(jobs).read_text().splitlines()):
            for row in tries(p, done):
                f.write(json.dumps(row) + "\n")
                f.flush()


if __name__ == "__main__":
    main()
