"""A hand that does not let go, and logs whose cause is known.

    python -m simq submit --track pkg4 --batch NAME --entry arm.firm:job --jobs FILE       python -m arm.firm jobs > FILE, and once more with known
    python -m arm.firm NAME... > arm/results/firm.json

start   healthy simulated arms that somebody goes on holding after the torque came on: does the program stop them, by which rule, and when does Enter count?
end     the same at the end of a motion, when the screen asks for a hand: does the arm let go before the key, and may the owner go on with the next step (arm.run.again)?
paces   healthy arms that nobody holds, at 8 to 55 ms per reading: when does Enter count?
late    one encoder freezes as the torque comes on, after its joint has moved: how far does the arm get before the torque goes?
known   one cause at a time, and what arm/why.py makes of the log alone

How firmly people hold is not known. The hand here is a spring at the middle of the forearm, and in about half of the runs a second one at the jaw: 0.5 to 10 N per mm, 80 N each at most, lifting by up to 30 mm and swaying
by 1 to 10 mm. All of that is assumed, so the counts are given by the force that came of it.
"""
import collections
import contextlib
import io
import json
from math import pi
import sys
import tempfile
from pathlib import Path
from unittest import mock

import mujoco as mj
import numpy as np

from rig import record
from . import player, predict, robot, room, run, setup, trial, watch
from .mockbridge import carried
from .robot import TAG
from .simbus import DT

TEST = dict(object="block", pick="P4", goal="P6", turn=90, size=None)
FORCES = (0., 15., 30., 45., 200.)      # N, the classes of the tables


class Grip:
    """One hand on a part of the arm: a spring with a damper from where that part was when the hand took it, plus what the hand does on purpose"""

    def __init__(self, bus, part, stiff, moves):
        self.bus, self.stiff, self.turn, self.moves, self.on, self.peak = bus, stiff, .02 * stiff, moves, False, 0.
        m, d = bus.m, bus.d
        self.b, self.at = m.body(part).id, np.array([0., 0., .03])
        if part == "Lower_Arm":
            self.at = .5 * d.xmat[self.b].reshape(3, 3).T @ (d.xpos[m.body("Wrist_Pitch_Roll").id] - d.xpos[self.b])
        advance = bus.advance

        def on():
            if not self.on:
                return advance()
            clock, end = bus.clock, bus.clock()
            t = bus.t0 + bus.n * DT
            while t < end - 1e-9:                   # the hand pushes anew in every step of the simulation
                t = min(end, t + DT)
                bus.clock = lambda: t + 1e-7
                self.push(t)
                advance()
            bus.clock = clock
        bus.advance = on

    def take(self):
        d = self.bus.d
        self.R = d.xmat[self.b].reshape(3, 3).copy()
        self.p, self.t, self.on = d.xpos[self.b] + self.R @ self.at, self.bus.clock(), True

    def let_go(self):
        self.on, self.bus.d.xfrc_applied[self.b] = False, 0.

    def push(self, t):
        m, d, b, v = self.bus.m, self.bus.d, self.b, np.zeros(6)
        R = d.xmat[b].reshape(3, 3)
        p, goes = d.xpos[b] + R @ self.at, self.moves(t - self.t)
        mj.mj_objectVelocity(m, d, mj.mjtObj.mjOBJ_BODY, b, v, 0)
        f = self.stiff * (self.p + goes[:3] - p) - 1.4 * np.sqrt(.4 * self.stiff) * (v[3:] + np.cross(v[:3], p - d.xpos[b]))
        q = self.turn * (room.turned(self.R @ R.T) + goes[3:]) - 1.4 * np.sqrt(.002 * self.turn) * v[:3]
        f, q = f * min(1., 80. / max(np.linalg.norm(f), 1e-9)), q * min(1., 6. / max(np.linalg.norm(q), 1e-9))
        self.peak = max(self.peak, float(np.linalg.norm(f)))
        d.xfrc_applied[b] = np.r_[f, q + np.cross(p - d.xipos[b], f)]


def moves(r, up, mm):
    """A hand that lifts by ``up`` mm within a second and sways by mm (rms) and 0.3 degrees for each of them"""
    rate, phase, size = 2. * pi * r.uniform(.4, 2., (6, 3)), r.uniform(0., 2. * pi, (6, 3)), np.r_[np.full(3, 1e-3 * mm), np.full(3, np.radians(.3 * mm))]
    return lambda t: np.sin(rate * t + phase).sum(1) * np.sqrt(2. / 3.) * min(1., 2. * t) * size + np.r_[0., 0., 1e-3 * up * min(1., t), 0., 0., 0.]


def drawn(r):
    """How somebody holds on"""
    log = lambda a, b: float(np.exp(r.uniform(np.log(a), np.log(b))))
    return dict(stiff=log(500., 10000.), up=float(r.uniform(0., 30.) * (r.random() < .7)), mm=log(1., 10.), hands=int(r.integers(1, 3)))


def attempt(a, fault=None, stage="hold", s=0., hand=None, read=None, folder=None, keys={}, first=False, gears=None, until=None):
    """One try with the block as the owner starts it. fault(bus, r) comes s seconds after ``stage`` began ("end": the hold after the motion), and so does the hand: "for" s it holds on. keys: other (s, key) for a
    sentence of room.Reader.KEYS. first: the arm was never weighed before. gears: its servos, see simbus.GEARS. until: a stage; the owner's key ends the try a moment after it began. -> what happened, the log"""
    r, c = np.random.default_rng([a, 87]), dict(predict.draw(predict.ASSUMED, a), **(gears or {}))
    if read:
        c["read_ms"] = read
    config = setup.mock_config()
    if not first:
        config.profile["loadScale"] = watch.calibrated(json.dumps(dict(predict.draw(predict.ASSUMED, a), **(gears or {}))), a, robot.Limits())
    spec = robot.spec_for(config)
    kin = trial.kin_for(spec)
    q0, low = player.home(kin), player.Hand(kin)
    while True:                                     # a start pose that the screen calls THERE
        start = q0 + r.uniform(-.24, .24, 6)
        if (start < kin.upper - run.INSIDE).all() and min(low.low(start + x * (q0 - start), .04) for x in np.linspace(0., 1., 6)) >= run.ABOVE:
            break
    world, at = trial.scene(TEST, c, 1000 * a, trial.nominal_sheet(), a)
    arm, bus = trial.direct(config, world, start)
    carried(bus, .2, 1.5)
    reader, shown, HELD = room.Reader(arm), [], run.Held
    reader.KEYS = tuple((w, *keys.get(w, (x, k))) for w, x, k in reader.KEYS)
    arm.tell, arm.hold, arm.comes = reader.tell, run.hold, run.WAITS_S
    seen, cycle, watching, grips = dict(stage=None, born=None, came=None, counts=None, proved=None, ran=0., hand=-9e9, began=False), arm._cycle, bus.watch, []
    palm, was = room.Outline(bus.m, but=room.HANDLESS), bus.zero.copy()
    fore, wrist, fixed = (bus.m.body(n).id for n in ("Lower_Arm", "Wrist_Pitch_Roll", "Fixed_Jaw"))
    parts = [(fore, .5 * bus.d.xmat[fore].reshape(3, 3).T @ (bus.d.xpos[wrist] - bus.d.xpos[fore])), (fixed, np.array([-.010, 0., .104]))]
    wags = []                                       # where the middle of the forearm and a fingertip are while the arm holds its first pose
    if hand:
        way = moves(r, hand["up"], hand["mm"])
        grips = [Grip(bus, part, hand["stiff"], way) for part in ("Lower_Arm", "Fixed_Jaw")[:hand["hands"]]]

    def tip(q):
        x, R = kin.fk(q)
        return x + kin.finger[1] * R[:, 0]

    def cycled(command):
        reader.look()
        if until and seen["stage"] == until and arm.clock() - seen["born"] > .5 and arm.key_at is None:
            arm.key()
        now, t = "end" if shown[0].went and command.phase == "hold" else shown[0].stage, arm.clock()
        if now != seen["stage"]:
            seen.update(stage=now, born=t, began=seen["began"] or now != "hold")
        if seen["came"] is None and arm.held_at is None and now == stage and t - seen["born"] >= s and (fault or hand):
            seen["came"] = t
            if fault:
                fault(bus, r)
            for g in grips:
                g.take()
        if grips and grips[0].on and t - seen["came"] >= hand["for"]:
            for g in grips:
                g.let_go()
        seen["on"] = seen.get("on", t)
        if shown[0].counts and seen["counts"] is None:
            seen["counts"] = t - seen["on"]
        cycle(command)
        if seen["proved"] is None and not shown[0].dumb():
            seen["proved"] = arm.clock() - seen["on"]

    def watched():
        watching()
        bus.next_truth -= .03
        if bus.on and seen["stage"] == "hold" and arm.gate.all() and not any(g.on for g in grips):
            wags.append([bus.d.xpos[b] + bus.d.xmat[b].reshape(3, 3) @ x for b, x in parts])
        if bus.on and arm.state == "enabled" and seen["came"] is not None:
            seen["ran"] = max(seen["ran"], 1e3 * float(np.linalg.norm(tip((bus.d.qpos[bus.qa] + was)[:6]) - tip(arm.goal[:6]))))
            seen["hand"] = max(seen["hand"], 1e3 * palm(bus.d)[:, 1].max())

    def held(*x):
        shown.append(HELD(*x))
        return shown[0]
    arm._cycle, bus.watch = cycled, watched
    with tempfile.TemporaryDirectory(dir=folder) as tmp, contextlib.redirect_stdout(io.StringIO()), mock.patch.object(run, "StopKey", lambda *_: reader), mock.patch.object(run, "Held", held), \
            mock.patch.object(sys, "stdin", mock.Mock(fileno=lambda: 0)):
        try:
            why, _, went = run.watched(arm, player.make(at, spec, {TAG: kin}, **predict.OPTIONS.get("block", {})), q0, tmp, "firm-00", ask=lambda text: "no film", controller="arm.player")
        finally:
            arm.close()
        rows = record.read_stream(next(Path(tmp).rglob("*.jsonl")))
    since = lambda t: None if t is None or seen["came"] is None else round(t - seen["came"], 2)
    text = "\n".join(reader.said)
    return dict(arm=a, came=seen["came"] is not None, why=why, rule=arm.rule, detail=arm.why[1][:200], stage=seen["stage"], went=went, began=seen["began"], again=bool(run.again(arm, why)), after_s=since(arm.stopped_at), counts_s=seen["counts"] and round(seen["counts"], 2),
                proved_s=seen["proved"] and round(seen["proved"], 2), named="Not yet: servo" in text, order="come" if run.HOLDS in text else "away" if run.AWAY in text else None, ran_mm=round(seen["ran"]), hand_mm=round(max(seen["hand"], -9e3)), N=round(max((g.peak for g in grips), default=0.)),
                swings_mm=np.linalg.norm(1e3 * np.ptp(wags, axis=0), axis=-1).round(1).tolist() if wags else None, widest_mrad=(1e3 * arm.least).round(1).tolist(), unproved=[int(i) for i in shown[0].dumb()] if shown else None), rows


def start(p):
    out = []
    for a in p["arms"]:
        r = np.random.default_rng([a, 88])
        for _ in range(p["each"]):
            hand = dict(drawn(r), **{"for": float(r.uniform(1., 12.))})
            out.append(dict(attempt(a, hand=hand, keys={"Enter starts the motion now": (max(1.5, hand["for"] - run.LET_GO_S + 1.5), "x")})[0], hand=hand))         # they let go before they press a key
    return out


def end(p):
    out = []
    for a in p["arms"]:
        r = np.random.default_rng([a, 89])
        hand, s, holds = dict(drawn(r), **{"for": 99.}), float(r.uniform(1., 3.)), float(r.uniform(.5, 4.))
        out.append(dict(attempt(a, stage="end", s=s, hand=hand, keys={"The motion is over": (s + holds, "x")})[0], hand=hand, holds_s=round(holds, 2)))
    return out


def paces(p):
    return [dict(attempt(a, read=read, keys={"Enter starts the motion now": (.1, "x")})[0], read_ms=read) for a in p["arms"] for read in (8., 18., 36., 55.)]


def late(p):
    return [dict(attempt(a, room.FAULTS[f"encoder {j} freezes"])[0], encoder=j) for a in p["arms"] for j in range(1, 7)]


KNOWN = {                               # name: (cause as arm/why.py calls it, what happens, when, the latest s after that)
    "held as the torque comes on": ("held", None, "hold", 0.),
    "held or pushed after the motion": ("held", None, "end", 3.),
    "loads 0.4 of what they were": ("scale", lambda b, r: setattr(b, "scaled", .4), "hold", 0.),
    "loads 2.5 times what they were": ("scale", lambda b, r: setattr(b, "scaled", 2.5), "hold", 0.),
    "loads 0.2 of the model's, first weighing": ("scale", lambda b, r: setattr(b, "scaled", .2), "hold", 0.),
    "loads dead": ("scale", lambda b, r: setattr(b, "unloaded", True), "go", 10.),
    "loads stuck": ("scale", lambda b, r: setattr(b, "same", True), "go", 10.),
    "cable, servos k to 7 silent": ("cable", lambda b, r: setattr(b, "mute", set(range(int(r.integers(2, 8)), 8))), "go", 10.),
    "one servo restarts": ("cable", lambda b, r: b.restart(int(r.integers(1, 8))), "go", 10.),
    "encoder freezes as the torque comes on": ("encoder", lambda b, r: b.stick([int(r.integers(1, 7))]), "hold", 0.),
    "encoder freezes in the motion": ("encoder", lambda b, r: b.stick([int(r.integers(1, 7))]), "go", 10.),
    "horn slips in the first seconds": ("horn", lambda b, r: room.slip(b, int(r.integers(1, 7)), float(r.choice([-1., 1.]) * r.uniform(.1, .8))), "hold", 3.),
    "horn slips in the motion": ("horn", lambda b, r: room.slip(b, int(r.integers(1, 7)), float(r.choice([-1., 1.]) * r.uniform(.1, .8))), "go", 10.),
    "thermometer dead": ("thermometer", lambda b, r: setattr(b, "cold", {int(r.integers(1, 8))}), "go", 10.),
    "a whole servo dies": ("servo", lambda b, r: room.dies(b, int(r.integers(1, 7))), "go", 10.),
}


def happened(a, name):
    """One known cause -> what happened, the log"""
    r = np.random.default_rng([a, 90, *name.encode()])
    cause, fault, stage, most = KNOWN[name]
    hand = dict(drawn(r), stiff=float(np.exp(r.uniform(np.log(2000.), np.log(10000.)))), **{"for": 99.}) if fault is None else None
    return attempt(a, fault, stage, float(r.uniform(0., most)), hand, keys={"The motion is over": (12., "x")}, first="first" in name.split(", ")[-1])


def known(p):
    from . import why
    out = [x for q in p.get("also", ()) for x in known(q)]
    for a in p["arms"]:
        for name in p.get("names", KNOWN):
            x, rows = happened(a, name)
            if x["rule"] in (None, "key"):          # nothing stopped this one
                out.append(dict(arm=a, name=name, stopped=False))
                continue
            got = why.judge(rows)
            out.append(dict(arm=a, name=name, stopped=True, rule=x["rule"], stage=x["stage"], detail=x["detail"], true=KNOWN[name][0], fits=got["fits"], possible=got["possible"], start=got["start"][0]))
    return out


def job(p):
    """simq entry. p: name of a list of this file -> what that takes"""
    return dict(p, code=trial.plays_hash(), rows={k: dict(start=start, end=end, paces=paces, late=late, known=known)[k](x) for k, x in p["do"].items()})


def known_jobs():
    """Other arms than those of pkg4-why01 (99801 to 99812), which found what was then mended in arm/why.py. The likeliest cause of the first day, a hand, is tried more often"""
    yield dict(do=dict(known=dict(arms=list(range(99821, 99833)), also=[dict(arms=list(range(99841, 99873)), names=[k for k, x in KNOWN.items() if x[0] == "held"])])))


def jobs():
    """New arms, in one job of about 20 minutes"""
    arms = lambda first, many: list(range(first, first + many))
    yield dict(do=dict(start=dict(arms=arms(99501, 48), each=2), end=dict(arms=arms(99561, 120)), paces=dict(arms=arms(99701, 32)), late=dict(arms=arms(99741, 16))))


def table(batch, got):
    done = [g["record"] for g in got if g["status"] == "done"]
    rows = lambda k: [x for g in done for x in g["rows"].get(k, ())]
    count = lambda x: {k: sum(y["rule"] == k for y in x) for k in sorted({y["rule"] for y in x})}
    spread = lambda x: [round(float(v), 2) for v in np.quantile(x, (0., .5, 1.))] if len(x) else None
    out = dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), code=sorted({g["code"] for g in done}), jobs=[len(done), len(got)], note=" ".join(__doc__.split("\n\n", 2)[2].split()), start={}, end={}, paces={}, late={})
    out["ended_before_the_hand_came"] = {str(k): n for k, n in sorted(collections.Counter(str(y["rule"]) for k in ("start", "end") for y in rows(k) if not y["came"]).items())}       # by rule. None: the screen's first THERE was
    #   gone again before the Enter, because a joint was at the end of its range, so the key ended it before any torque
    for k in ("start", "end"):
        for lo, hi in zip(FORCES, FORCES[1:]):
            x = [y for y in rows(k) if lo <= y["N"] < hi and y["came"]]
            alone = [y for y in x if y["rule"] != "key"]                    # the arm let go by itself, or held still in doubt
            out[k][f"{lo:.0f} to {hi:.0f} N"] = dict(runs=len(x), stopped_by=count(alone)) | (
                dict(encoders_not_proved=sum("did not follow the trembling" in y["detail"] for y in alone), named=sum(y["named"] for y in x), enter_counts_s=spread([y["counts_s"] for y in x if y["counts_s"]])) if k == "start" else
                dict(next_step=sum(y["again"] for y in x), next_step_without_load=sum(y["again"] and y["rule"] != "load" for y in x)))
        for n, name in enumerate(("one hand, at the forearm", "a second one at the jaw"), 1):
            x = [y for y in rows(k) if y["hand"]["hands"] == n and y["came"]]
            out[k][name] = dict(runs=len(x), stopped_by=count([y for y in x if y["rule"] != "key"]))
    held = [y["proved_s"] for y in rows("start") if y["proved_s"]]
    out["start"]["proved_s"] = dict(runs=len(held), spread=spread(held))
    for read in sorted({y["read_ms"] for y in rows("paces")}):
        x = [y for y in rows("paces") if y["read_ms"] == read]
        out["paces"][f"{read:.0f} ms"] = dict(runs=len(x), stopped_by=count([y for y in x if y["rule"] != "key"]), proved_s=spread([y["proved_s"] for y in x if y["proved_s"]]), enter_counts_s=spread([y["counts_s"] for y in x if y["counts_s"]]))
    for j in range(1, 7):
        x = [y for y in rows("late") if y["encoder"] == j and y["came"]]
        out["late"][f"encoder {j}"] = dict(runs=len(x), stopped_by=count(x), motion_began=sum(y["began"] for y in x), asked_for_a_hand=sum(y["order"] == "come" for y in x), after_s=spread([y["after_s"] for y in x]), fingertip_ran_mm=max((y["ran_mm"] for y in x), default=None),
                                             hand_behind_mm=max((y["hand_mm"] for y in x), default=None))
    out["known"] = {}
    for name in KNOWN:
        x = [y for y in rows("known") if y["name"] == name]
        y = [z for z in x if z["stopped"]]
        out["known"][name] = dict(cause=KNOWN[name][0], runs=len(x), stopped_by=count(y), it_fits=sum(z["true"] in z["fits"] for z in y), alone=sum(z["fits"] == [z["true"]] for z in y), at_least_possible=sum(z["true"] in z["fits"] + z["possible"] for z in y),
                                  another_start=sum(z["start"] == "yes" for z in y))
    return out


if __name__ == "__main__":
    if sys.argv[1:] in (["jobs"], ["known"]):
        print("\n".join(json.dumps(j) for j in dict(jobs=jobs, known=known_jobs)[sys.argv[1]]()))
    elif sys.argv[1:] and not sys.argv[1].startswith("-"):
        from simq import store
        print(json.dumps(table(sys.argv[1:], [g for b in sys.argv[1:] for g in store.results(b)]), indent=1))
    else:
        raise SystemExit(__doc__)
