"""One stored job once more, and everything that the option sight got at each look written to a file. World side: runs beside the scorer. A study, never a score. Simulated.

    entry study18.record:one, parameters of the stored job and "entry" (that of its list) and "keep" (study18/lists.py)

How it is made. The controller of a scored run works in a closed process, from which nothing comes out but commands and its log. So after the run a second controller in this process gets the program and the very
readings of the run, as in study10/logs.py, and what its option sight is given is copied on the way in. Its log has to be the one of the scored controller, or the job fails.

Two files that never meet:
  runs/ID.npz and programs/ID.pkl under HOME      what the controller had: frames, joints, commands, trims, the model that it laid over the points, the fit that it made. No condition, no true offset, no verdict
  the record of the job, runs[n]["study18"]       the true offsets at each frame and at the beginning of each phase. study18/looks.py, collect, makes truth.json of them, which only the scorer reads
"""
from dataclasses import asdict, is_dataclass
import hashlib
import io
import json
import os
import pickle
from unittest.mock import patch

import numpy as np

import control
from control import sight
from plant import frames
from rig import api
from score import closed, inside
from simq import store

HOME = store.HOME.parent.parent / "study18-looks" / "try" if os.environ.get("SIMQ_SMOKE") else store.HOME.parent / "study18-looks"        # a smoke run has a queue folder of its own, below the usual one


def named(*what):
    return hashlib.sha256("|".join(map(str, ("study18", *what))).encode()).hexdigest()[:16]


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    part = path.with_name(f"{path.name}.{os.getpid()}.part")
    part.write_bytes(data)
    os.replace(part, path)
    return hashlib.sha256(data).hexdigest()


# --- world side: the true offsets -----------------------------------------------------------------------
def state(own, robot):
    """{hand: what is off, in the terms of the first frame, as plant.frames.Own.true says it, not rounded and with the turn}"""
    from scipy.spatial.transform import Rotation
    c, out = robot.sent, {}
    x = np.array([c.base[0] if c.base else 0., 0., 0.])
    for k in "ab":
        p, R = robot.kin[k].fk(c.q[k])
        site = robot.v.site(k + "tcp")
        out[k] = dict(true_mm=(1e3 * (site.xpos - own.moved - p - x)).tolist(), turn_mrad=(1e3 * Rotation.from_matrix(site.xmat.reshape(3, 3) @ R.T).as_rotvec()).tolist(), sent_mm=(1e3 * (p + x)).tolist())
    return out


class Truth:
    """Stands in for plant.frames.Own.after and notes what is true, after the frame has been handed on."""

    def __init__(self):
        self.runs, self.plain = {}, frames.Own.after

    def __call__(self, own, robot, command, reading):
        n = len(own.looked)
        out = self.plain(own, robot, command, reading)
        run = self.runs.setdefault(id(own), dict(own=own, looks=[], phases=[], was=None))
        if len(own.looked) > n:
            run["looks"].append(dict(t=float(reading.t), hands=state(own, robot)))
        if command.phase != run["was"]:
            run["was"] = command.phase
            run["phases"].append(dict(phase=command.phase, t=float(reading.t), hands=state(own, robot)))
        return out


# --- controller side ------------------------------------------------------------------------------------
def copied(d):
    return {k: np.array(v, dtype=float) for k, v in d.items()}


class Notes:
    def __init__(self):
        self.looks, self.phases, self.exact, self.part, self.was = [], [], {}, None, None

    def find(self, plain):
        def find(cloud, model, tag, bulk=0.):
            f = plain(cloud, model, tag, bulk)
            self.exact[tag] = None if f is None else {k: v.tolist() if hasattr(v, "tolist") else v for k, v in f.items()}
            return f
        return find

    def see(self, plain):
        def see(part, image, name):
            ctl, c, r = part.ctl, part.ctl.plain, part.ctl.reading
            self.exact = {}
            x = dict(at=name, n=part.tried, t=float(r.t), exposed=float(r.look.t), arms=part.arms, base=float(c.base[0]) if c.base else 0., open={k: float(c.jaw[k].open_m) for k in "ab"}, phase=c.phase,
                     plan=copied(c.q), trim=copied(ctl.trim), shift=copied(ctl.shift), goals=copied(part.goals), now=copied(part.now),
                     read=dict(q=copied(r.q), jaw={k: float(v) for k, v in r.jaw.items()}, base=None if r.base is None else [float(v) for v in r.base], wrist_N={k: None if v is None else float(v) for k, v in r.wrist_N.items()}))
            before = len(part.log["looks"])
            out = plain(part, image, name)
            m, v = part.model.m, part.model.v
            x.update(q={k: ctl.moved(k, c.q[k], ctl.trim[k], ctl.shift[k])[0] for k in "ab"}, fits=self.exact, notes=inside.plain(part.log["looks"][before:]), image=image, xpos=v.geom_xpos.copy(), xmat=v.geom_xmat.copy())
            self.looks.append(x)
            return out
        return see

    def during(self, plain):
        def during(part, name, u):
            plain(part, name, u)
            self.part = part
            if name != self.was:
                self.was = name
                c = part.ctl.plain
                self.phases.append(dict(phase=name, plan=copied(c.q), base=float(c.base[0]) if c.base else 0., trim=copied(part.ctl.trim), goals=copied(part.goals), now=copied(part.now)))
        return during


def again(x):
    """x: score.closed.Player of a finished run -> (notes, log, why it stopped, program, spec, kinematics)"""
    prog, spec, kin = inside.unpack(x.given)
    ctl, why, notes = control.make(prog, spec, kin, **x.options), None, Notes()
    with patch.object(sight, "find", notes.find(sight.find)), patch.object(sight.Sight, "see", notes.see(sight.Sight.see)), patch.object(sight.Sight, "during", notes.during(sight.Sight.during)):
        try:
            for b in x.readings:
                if ctl.step(pickle.loads(b)) is None:
                    break
        except api.Stopped as stop:
            why = str(stop)
    return notes, inside.plain(ctl.log), why


def text(x):
    def other(v):
        if hasattr(v, "tolist"):
            return v.tolist()
        if is_dataclass(v):
            return asdict(v)
        raise TypeError(type(v))
    return json.dumps(x, default=other)


def keep(p, x, notes):
    """Writes what the controller of this run had. -> what the record says about it"""
    k = p["keep"]
    program = named("program", p["set"], p["index"], k["robot"], json.dumps([p["options"], p["planner"]], sort_keys=True), p.get("draw", 0))
    run = named("run", program, k.get("variant"), x.name)
    given = save(HOME / "programs" / f"{program}.pkl", x.given)
    looks, model = notes.looks, notes.part.model if notes.part else None
    if model is None:
        return dict(run=run, program=program, looks=0)
    m, held = model.m, dict(images=np.array([z.pop("image") for z in looks], dtype=np.uint16), xpos=np.array([z.pop("xpos") for z in looks]), xmat=np.array([z.pop("xmat") for z in looks]))
    segments = [dict(name=s.name, t0=float(s.t0), t1=float(s.t1), grip=s.grip) for s in notes.part.ctl.prog.segments]
    meta = dict(run=run, program=program, set=p["set"], index=p["index"], task=notes.part.ctl.prog.c["room"]["item"], robot=k["robot"], body=p.get("body", "outboard155"), hand=p.get("hand", "broad"), settings=asdict(notes.part.s),
                looks=looks, phases=notes.phases, segments=segments, names=list(model.names))
    f = io.BytesIO()
    np.savez_compressed(f, **held, type=m.geom_type.copy(), size=m.geom_size.copy(), meta=np.frombuffer(text(meta).encode(), dtype=np.uint8))
    return dict(run=run, program=program, looks=len(looks), sha256=save(HOME / "runs" / f"{run}.npz", f.getvalue()), given=given, bytes=len(f.getvalue()))


def one(p):
    from bodies import trial
    from score import run
    from study10 import again as redrawn
    p, kept, check, truth = dict(p, study=True), [], closed.Closed.check, Truth()
    entry, group = {"score.run:one": run.one, "study10.again:one": redrawn.one, "bodies.trial:one": trial.one}[p.pop("entry")], p.pop("keep")
    whole = dict(p, keep=group)

    def checked(box, runs):
        for x in runs:
            if x.how != "D":
                notes, log, why = again(x)
                if x.log is not None and log != x.log:
                    raise RuntimeError(f"The second controller of run {x.name} says something else than the first")
                kept.append((x.name, dict(keep(whole, x, notes), log=log.get("sight"), why=why)))
        return check(box, runs)
    with patch.object(closed.Closed, "check", checked), patch.object(frames.Own, "after", lambda own, *given: truth(own, *given)):
        out = entry(p)
    mine, ran = dict(kept), list(truth.runs.values())
    for r in out["runs"]:
        if r["condition"]["name"] in mine:
            z = next(x for x in ran if x["own"].looked == r["metrics"]["sight"] and x["own"].turned == bool(r["condition"].get("turned")) and not x.get("taken")) if len(ran) != len(mine) else ran[r["metrics"]["order"]]
            z["taken"] = True
            if z["own"].looked != r["metrics"]["sight"]:
                raise RuntimeError("The true offsets belong to another run")
            r["study18"] = dict(mine[r["condition"]["name"]], keep=group, true=dict(looks=z["looks"], phases=z["phases"]))
    return out
