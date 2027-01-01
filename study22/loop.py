"""The third form of sight in the loop: candidate 8 with it, beside the stored runs of candidate 8. Simulated, camera controller, used requests only. Every job is a study.

    python -m study22.lists jobs built                 4 jobs
    python -m study22.lists jobs gate [find|check]     90 jobs, 45 for each half
    python -m study22.loop read BATCH ...              won and lost beside the stored runs of candidate 8 (p3r-r8, p3r-r8-turned), by name and condition; presses; what the hands are off at the grip
    entry study22.loop:one, --track pkg3 --priority 25 --timeout 7200

One job is the stored one of candidate 8 for that request with the two settings second and sent of sight, under all six conditions. study18/record.py goes round the run: it keeps the looks, and the true offsets in the record.
Beside that stands for every run a file with all commands and readings of its joints every 20 ms (paths), which the controller had itself: where the play of a joint lay can be read from it without another run.
"""
import json
from unittest.mock import patch

import numpy as np

from plant import candidate8
from plant.trial7 import merged
from simq import store

from . import lists

ARM = merged(candidate8.ARMS["r8"], dict(options=dict(sight=dict(second=True, sent=True))))
BUILT = ("fresh7", 43), ("fresh7", 23), ("fresh7", 106), ("homesthree", 160)       # of lists.BUILT, so that no more than 100 jobs are needed in all
EVERY = 4               # ticks


def job(k, why, arm=ARM):
    return json.loads(json.dumps(dict(set=k[0], index=k[1], controller="camera", conditions=lists.SIX, contacts="all", entry="score.run:one", keep=dict(robot="simple", arm="third", stored=None, why=why), **arm)))


def jobs(group, half=None):
    if group == "built":
        return [job(k, "built") for k in BUILT]
    out = []
    for name, some in lists.groups().items():
        halves = lists.halves(some)
        out += [job(k, f"{name} {halves[k]}") for k in halves if half in (None, halves[k])]
    return out


def home():
    from study18 import record
    return record.HOME.with_name("study22-looks") if record.HOME.name == "study18-looks" else record.HOME.parent.parent / "study22-looks" / "try"


def one(p):
    from study18 import record
    import control
    again, keep, paths = record.again, record.keep, {}

    def spied(x):
        """The second controller that study18/record.py plays the finished run to, with a look at what goes in and out"""
        rows, make, inside = [], control.make, []

        def made(*given, **more):
            inside.append(0)
            try:
                ctl = make(*given, **more)
            finally:
                inside.pop()
            if inside:                                      # make calls itself for the parts that stand around a controller
                return ctl
            step = ctl.step

            def logged(r):
                c = step(r)
                if c is not None and len(rows) % EVERY == 0:
                    rows.append((c.phase, r.t, *c.q["a"], *c.q["b"], *r.q["a"], *r.q["b"], *(c.jaw[k].open_m for k in "ab"), *(r.jaw[k] for k in "ab"), *(r.wrist_N[k] or 0. for k in "ab")))
                elif c is not None:
                    rows.append(None)
                return c
            return Spied(ctl, logged)
        with patch.object(control, "make", made):
            out = again(x)
        paths[x.name] = [z for z in rows if z]
        return out

    def kept(whole, x, notes):
        out, rows = keep(whole, x, notes), paths.pop(x.name)
        names = list(dict.fromkeys(z[0] for z in rows))
        file = home() / "paths" / f"{out['run']}.npz"
        file.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(file, names=np.array(names), phase=np.array([names.index(z[0]) for z in rows], dtype=np.int16), rows=np.array([z[1:] for z in rows], dtype=np.float32))
        return out
    with patch.object(record, "HOME", home()), patch.object(record, "again", spied), patch.object(record, "keep", kept):
        return record.one(p)


class Spied:
    def __init__(self, ctl, step):
        self.ctl, self.step = ctl, step

    def __getattr__(self, name):
        return getattr(self.ctl, name)


# --- reading ------------------------------------------------------------------------------------------------
PRESS = 10.             # N


def runs(*batches):
    """Every finished run of the lists: a dict of what it did, beside what candidate 8 did with the same request in the same condition"""
    from . import again
    stored = lists.gate()
    for batch in batches:
        for x in again.rows(batch):
            p = x["params"]
            if x["status"] != "done":
                yield dict(batch=batch, set=p["set"], index=p["index"], broken=x["status"])
                continue
            for r in x["record"]["runs"]:
                row, c, z = candidate8.row(r), r["condition"]["name"], r.get("study18")
                first = stored.get((p["set"], p["index"]), {}).get(c)
                out = dict(batch=batch, why=p["keep"]["why"], set=p["set"], index=p["index"], condition=c, task=row["task"], familiar=row["familiar"], ok=row["ok"], press=row["press"], said=f"{row['cause']} {row['first']}" if not row["ok"] else "", end_s=row["end_s"],
                           first=first, anew=((r["metrics"].get("controller") or {}).get("anew") or {}).get("hands") or [], stepper=r.get("stepper") or r["metrics"].get("stepper"), off={})
                if z and z.get("looks"):
                    run = again.looks.Run(z["run"], home())
                    out["off"] = {k: np.round(v, 1).tolist() for k, v in again.error(run, r, again.made(run)).items()}
                yield out


def read(*batches):
    every = list(runs(*batches))
    for x in every:
        if "broken" in x:
            print("NO RESULT", x)
    every = [x for x in every if "broken" not in x]
    groups_ = sorted({x["why"] for x in every}) + ["all", "without bowls and plates"]
    for g in groups_:
        mine = [x for x in every if g in ("all", x["why"], "without bowls and plates" if x["task"] not in ("bowl", "plate") else None) and x["first"]]
        if not mine:
            continue
        print(f"\n{g}: {len({(x['set'], x['index']) for x in mine})} requests")
        for c in lists.SIX:
            some = [x for x in mine if x["condition"] == c]
            won, lost = ([f"{x['task']} {x['set']} {x['index']}" for x in some if x["ok"] == good and x["first"]["ok"] != good] for good in (True, False))
            above = [sum(y["ok"] and (y["press"] or 0) > PRESS for y in z) for z in ([x["first"] for x in some], some)]
            print(f"  {c:18} delivered {sum(x['first']['ok'] for x in some):3} -> {sum(x['ok'] for x in some):3} of {len(some)}, above 10 N {above[0]} -> {above[1]}" + (f"; won {', '.join(won)}" if won else "") + (f"; LOST {', '.join(lost)}" if lost else ""))
    for x in every:
        f = x["first"]
        if f is None or x["ok"] != f["ok"] or not x["ok"]:
            print(f"{x['why']:14} {x['task']:9} {x['set']:9} {x['index']:3} {x['condition']:17}", "-" if f is None else "ok  " if f["ok"] else "lost", "->", "ok  " if x["ok"] else "lost", "off at grip", {k: round(float(np.linalg.norm(v)), 1) for k, v in x["off"].items()}, "| was:", "" if f is None or f["ok"] else f"{f['cause']} {f['first']}"[:150], "| is:", x["said"][:150])
    return every


if __name__ == "__main__":
    import sys
    if sys.argv[1:2] == ["read"]:
        read(*sys.argv[2:])
    else:
        print(__doc__)