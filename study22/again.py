"""The third form of sight (control/sight.py, Anew) over the stored looks of study 18 and round 9, without the simulator. Simulated data, camera controller, used requests only.

    python -m study22.again count HALF BATCH ... FILE        HALF: find, check or all; BATCH: finished lists whose runs study18/record.py has kept (s18-looks1 and s18-second1, r9-try, r9-second); FILE: gets a row for every run

Why not study18/second.py: the third form reckons with the commands that the hand sends while it feels for the table beside a dish, and no stored look has those. So the whole controller plays its program here against a robot of
joints with play, and nothing else of physics: every joint stands within half the play of its command, where the last motion has left it. At a look it gets the stored frame, and its joints stand to the commands as they did in the stored
run. The size of the play is the middle of what those five joints showed. The table answers at the height at which it did in the stored run. The run ends here when the last hand has begun to close.
A hand counts as in study18/looks.py: the correction in force as its jaws begin to close, and what the hand was off there in the stored run.
WHAT THIS CAN'T SAY. The offset at the grip is that of the run of the second form, in which the hand stood a few mm elsewhere, so a joint may have come to lie on the other side of its play. Friction, sag and servos that stand off by themselves are only in the readings of the looks. Nothing here says that a run is delivered.
"""
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

import bodies
import control
from rig import api
from simq import store
from study18 import looks, lists as lists18

HOMES = {name: store.HOME.parent / folder for name, folder in (("s18-looks1", "study18-looks"), ("s18-second1", "study18-looks"), ("r9-second", "round9-looks"), ("r9-try", "round9-looks"))}
FORMS = dict(first={}, second=dict(second=True), third=dict(second=True, sent=True))
HALF = .0025            # rad: a hand whose joints show less rests, and gets the play of the other one


def rows(batch):
    last = {}
    with open(store.HOME / "results" / f"{batch}.jsonl") as f:
        for x in map(json.loads, f):
            last[x["job"]] = x
    return last.values()


def half(name, index):
    """Requests of study 18 keep their halves, those of round 9 go by the rule of study22/lists.py"""
    return lists18.halves().get((name, index)) or ("find", "check")[int(hashlib.sha256(f"study22|{name}|{index}".encode()).hexdigest(), 16) % 2]


def stored(batch, which="all"):
    """Every kept run of a list: (looks.Run, parameters of the job, row of the record)"""
    for x in rows(batch):
        p = x["params"]
        if x["status"] != "done" or which not in ("all", half(p["set"], p["index"])):
            continue
        for r in x["record"]["runs"]:
            z = r.get("study18")
            if z and z.get("looks"):
                yield looks.Run(z["run"], HOMES[batch]), p, r


class Fake:
    """Joints with play, a table that answers a touch and a camera that gives the stored frames"""

    def __init__(self, run, spec, kin, log, seed=0):
        self.run, self.spec, self.kin, self.rng = run, spec, kin, np.random.default_rng(seed)
        last = run.looks[-1]
        size = {k: float(np.median(np.abs(last.read["q"][k] - last.q[k])[1:])) for k in "ab"}
        most = max(size.values())
        self.room = {k: np.r_[0., np.full(5, v if v >= HALF else most)] for k, v in size.items()}
        feel = (log or {}).get("feel") or {}
        self.table = None if feel.get("touch_mm") is None else 1e-3 * feel["touch_mm"]
        self.q, self.n, self.stood, self.planned, self.frames, self.look, self.sent = None, 0, 0, None, list(run.looks), None, []

    def reading(self, c, ctl):
        dt, N = self.spec.period_s, {k: 20. + self.rng.normal(0., .03) for k in "ab"}
        if c is not None:
            self.q = {k: np.clip(self.q[k], c.q[k] - self.room[k], c.q[k] + self.room[k]) for k in "ab"}
            self.stood = self.stood + 1 if c.phase == "+Sight" else 0
            self.look = None
            if self.stood == 70 and self.frames:
                z = self.frames.pop(0)
                self.q = {k: np.array(c.q[k]) + z.read["q"][k] - z.q[k] for k in "ab"}
                self.look = api.Look(t=self.n * dt, valid=True, image=z.image)
            if c.phase.startswith("+feel") and self.table is not None:
                part = next(x for x in ctl.parts if type(x).__name__ == "Feel")
                k = part.probe["tag"] if part.probe else part.tag
                at = ctl.height(k, self.q[k]) - ctl.height(k, ctl.plain.q[k]) + (part.s.hover if part.probe else 0.)
                N[k] += 3. * (at <= self.table + 2e-4)
            self.n += 1
        else:
            self.q = {k: np.array(v, dtype=float) for k, v in zip("ab", ctl.prog.at(0.)[1])}
        none = {k: np.zeros(6) for k in "ab"}
        return api.Reading(t=self.n * dt, age=0., fresh=True, q={k: v.copy() for k, v in self.q.items()}, load=none, jaw={k: ctl.prog.gap if c is None else c.jaw[k].open_m for k in "ab"}, jaw_load=dict(a=0., b=0.), wrist_N=N,
                           base=(0., 0.) if c is None or c.base is None else (c.base[0], 0.), look=self.look)


def play(run, options, log, form, keep=False):
    """-> ({hand: m, the correction in force as its jaws begin to close}, log of the controller, why it stopped, commands if keep)"""
    prog, spec, kin = run.given()
    options = json.loads(json.dumps(options))
    options["sight"] = {**{k: v for k, v in (options["sight"] if isinstance(options["sight"], dict) else {}).items() if k not in ("second", "sent")}, **form}
    out, why, grips, sent = {}, None, run.grips(), []
    with bodies.using(run.body, run.hand):
        ctl = control.make(prog, spec, kin, **options)
        robot = Fake(run, spec, kin, log)
        inner = ctl
        while not hasattr(inner, "parts"):          # the guard, which only watches, stands around it
            inner = inner.ctl
        eyes = next(x for x in inner.parts if type(x).__name__ == "Sight")
        r = robot.reading(None, inner)
        try:
            while len(out) < len(grips):
                c = ctl.step(r)
                if c is None:
                    break
                if keep:
                    sent.append(np.r_[c.q["a"], c.q["b"], c.jaw["a"].open_m, c.jaw["b"].open_m])
                for k, name in grips.items():
                    if c.phase == name and k not in out:
                        out[k] = (eyes.goals[k] * eyes.now[k])[:3] if k in eyes.goals else np.zeros(3)
                r = robot.reading(c, inner)
        except api.Stopped as stop:
            why = str(stop)
    return out, ctl.log, why, sent


def error(run, r, goals):
    """{hand: mm, left wrong as its jaws begin to close, by the offsets of the stored run}. Scoring: the only place that reads what was true"""
    out = {}
    for k, name in run.grips().items():
        there = next((x for x in r["study18"]["true"]["phases"] if x["phase"] == name), None)
        if there is not None and k in goals and k in run.looks[0].arms:
            out[k] = np.array(there["hands"][k]["true_mm"]) + 1e3 * goals[k]
    return out


def made(run):
    """{hand: m}: the correction that was in force in the stored run itself"""
    at = {x["phase"]: x for x in reversed(run.phases)}
    return {k: np.array(at[n]["goals"][k][:3]) * at[n]["now"][k][:3] if k in at[n]["goals"] else np.zeros(3) for k, n in run.grips().items() if n in at}


# --- the count ------------------------------------------------------------------------------------------------
def count(which, *batches, out=None):
    """The dishes and hand-overs of these lists, of which alone the third form does something of its own, played with it over the runs of the second form -> rows. So ``second`` is what the hands were off in the loop itself. ``first``: in the run
    of candidate 8 with the same errors, where there is one. ``out``: a file that gets every row at once and is gone on with"""
    done = [json.loads(x) for x in open(out)] if out and Path(out).exists() else []
    have, first = {x["run"] for x in done}, {}
    for batch in batches:
        name = lambda run, p, r: (run.set, run.index, run.robot, r["condition"]["name"], p.get("draw", 0))
        mine = [(run, p, r) for run, p, r in stored(batch, which) if run.task in ("bowl", "plate", "handoff") and not p["keep"].get("variant")]
        second = lambda p: bool((p["options"]["sight"] if isinstance(p["options"]["sight"], dict) else {}).get("second"))
        first.update({name(*x): error(x[0], x[2], made(x[0])) for x in mine if not second(x[1])})
        for run, p, r in mine:
            if run.id in have or not second(p):
                continue
            goals, told, why, _ = play(run, p["options"], r["metrics"].get("controller") or {}, FORMS["third"])
            row = dict(run=run.id, batch=batch, set=run.set, index=run.index, task=run.task, robot=run.robot, condition=r["condition"]["name"], draw=p.get("draw", 0), ok=bool(r["delivered_with_touch"]), why=why, hands=(told.get("anew") or {}).get("hands") or [])
            first_ = first.get(name(run, p, r)) or {}
            for f, v in dict(first=first_, second=error(run, r, made(run)), third=error(run, r, goals)).items():
                row[f] = {k: x.tolist() for k, x in v.items()}
            done.append(row)
            if out:
                with open(out, "a") as f:
                    f.write(json.dumps(row) + "\n")
    return done


def show(rows_, limit=looks.WRONG):
    """Hands that are off sideways by more than ``limit`` mm, and by more than that in all. In height a hand on a dish goes by its touch and not by sight, so that only the first count says something of it. A hand counts where all forms came to its grip"""
    table = defaultdict(lambda: np.zeros(7, dtype=int))
    for x in rows_:
        cam = "turned camera" if x["condition"].endswith("-turned") else "moved camera or no error"
        for k in x["third"]:
            if k not in x["second"] or k not in x["first"]:
                continue
            v = [np.array(x[f][k]) for f in ("first", "second", "third")]
            row = [*(float(np.hypot(*z[:2])) > limit for z in v), *(float(np.linalg.norm(z)) > limit for z in v), 1]
            for title in (f"all, {cam}", f"{x['task']}, {cam}", f"{x['robot']} robot, {cam}"):
                table[title] += row
    for title, (a, b, c, d, e, f, n) in sorted(table.items()):
        print(f"{title:44} hands off by more than {limit:g} mm sideways: candidate 8 {a:3}, second form {b:3}, third form {c:3} of {n}; in all three directions {d:3}, {e:3}, {f:3}")
    return {k: v.tolist() for k, v in table.items()}


if __name__ == "__main__":
    what, *more = sys.argv[1:] or ["help"]
    if what == "count":
        show(count(*more[:1], *more[1:-1], out=more[-1]))
    else:
        print(__doc__)