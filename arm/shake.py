"""Does a healthy servo follow the trembling, and does a sick one?

    python -m arm.shake jobs > FILE
    python -m simq submit --track pkg4 --batch NAME --entry arm.shake:job --jobs FILE
    python -m arm.shake NAME... > arm/results/shake.json

Made-up arms whose servos are drawn as others have measured them (simbus.Published, predict.ASSUMED, sources: arm/sources.json, "servo loop"), once with the P value of the factory, 32, and once with the 16 that the
software of the arm's kit writes. "before" is the trembling as it was at d5b571a: 12 to 22 mrad, never more, and a reading had followed once it changed by more than 2 ticks, in 5 s. "now" grows it (robot.Limits.grows),
wants more than 4 ticks to and fro, and has 6 s.

alone       one joint without an arm, with the weight that it carries at the start pose: how many of so many draws had not followed the trembling of before after 5 s, by friction (times the bench value) and play (mrad)
healthy     a whole start, and nobody holds the arm: how many end because a joint did not follow, and which joints were it? swings_mm: how far the middle of the forearm and a fingertip go to and fro, from end to end
slow        the owner's slow motion on healthy arms: what stopped it? stands_s: the longest that the reading of a joint stood still
stages      an encoder that has followed stands still from some moment of a stage on, each of the six in each stage of a try with the block, while the arm waits in doubt, in the feeling phase of a try with the spoon (its
            descent takes up to 4.8 s, and nothing may tremble in it) and in the slow motion: what stopped the arm, after how many s, how far was the fingertip off by then, and how often did the screen ask for a hand? "without" are the same runs on some of the arms, but nobody counts how long a reading stands still
            (robot.Limits.numb)
frozen      an encoder stands still from the moment the torque comes on
flickers    the same, but its last digit goes on changing by up to so many ticks to either side
creeps      the same, but the number creeps away by itself, 0.02 to 0.06 rad/s, always the same way
shows 30    an encoder shows 30 percent of what its joint does. The servo believes it and turns the joint three times as far, so its number follows every goal: no trembling can find that
freezes     an encoder stands still 3.9 s after the torque came on, when it has already followed: how long until the torque goes (after_s), and how far is the fingertip off by then?
"""
import dataclasses
import json
import sys
from unittest import mock

import numpy as np

from rig import play
from . import firm, predict, robot, room, run, trial, watch

NEVER = (np.inf,) * 3                               # for robot.Limits.numb: nobody counts how long a reading stands still
BEFORE = dict(grows=(1., 0., 0.), numb=NEVER)       # a joint that stands still gets the same trembling again
ODD = ("frozen", "flickers by 1", "flickers by 2", "creeps", "shows 30", "freezes")


def sick(kind, k):
    """A fault for firm.attempt: what the encoder of joint k (0 to 5) shows from now on, to whoever reads it and to the servo itself"""
    def fault(bus, r):
        if kind == "shows 30":
            place, true = bus.angles()[k], bus.angles

            def angles():
                q = true()
                q[k] = place + .3 * (q[k] - place)
                return q
            bus.angles = angles
            return
        bus.stick([next(i for i, (n, _) in bus.map.items() if n == k)])
        if kind not in ("frozen", "freezes"):
            place, read, began = bus.stuck[k], bus.read_positions, bus.d.time
            most, rate = (int(kind[-1]), 0.) if kind != "creeps" else (0, float(r.choice([-1., 1.]) * r.uniform(.02, .06)))

            def reads(ids):
                bus.stuck[k] = place + rate * (bus.d.time - began) + int(r.integers(-most, most + 1)) / 651.9
                return read(ids)
            bus.read_positions = reads
    return fault


def start(a, gain, old, kind=None, k=0):
    """One start, until Enter counts and a key ends it, or until the program does"""
    when = dict(stage="hold", s=3.9) if kind == "freezes" else {}
    limits = dataclasses.replace(robot.Limits(), **(BEFORE if old else {}))
    with mock.patch.object(robot, "SWUNG", 2.5 / 651.9 if old else robot.SWUNG), mock.patch.object(trial.direct, "__defaults__", (limits,)), mock.patch.multiple(run, LET_GO_S=5. if old else run.LET_GO_S, WARN_S=3. if old else run.WARN_S):
        x, _ = firm.attempt(a, sick(kind, k) if kind else None, gears=dict(gain=gain), first=True, keys={"Enter starts the motion now": (9. if when else .1, "enter" if kind else "x")}, until="to start" if kind else None, **when)
    return dict({n: x[n] for n in ("arm", "rule", "detail", "stage", "began", "proved_s", "ran_mm", "after_s", "swings_mm", "widest_mrad", "unproved")}, gain=gain, old=old, kind=kind, joint=k + 1)


def slow(a, gain, fault=None, phase=None, s=0., limits=robot.Limits()):
    """The slow motion, with everything that comes before it: of a healthy arm, or with a fault s seconds after a phase began"""
    from . import calibrate, player, setup
    config, q0 = setup.mock_config(), player.home(trial.kinematics("stock"))
    world, _ = trial.scene(dict(object="block", pick="P1", goal="P2", turn=90), dict(predict.draw(predict.ASSUMED, a), gain=gain), a, trial.nominal_sheet())
    arm, bus = trial.direct(config, world, q0, limits)
    eyes = watch.Eyes(run.Held(calibrate.Excite(arm.spec, q0), arm, watch.Hands(arm), q0), arm, bus, fault, phase, s)
    why = play.run(arm, eyes)
    arm.close()
    out = dict(arm=a, gain=gain, why=why, rule=arm.rule, detail=arm.why[1], seconds=round(arm.reading.t, 1), stands=eyes.stands)
    return dict(out, came=eyes.at is not None, after_s=eyes.at and round((arm.held_at or arm.stopped_at) - eyes.at, 2), off_mm=round(1e3 * eyes.tip_m)) if fault else out


STAGES = {"hold": (run.LET_GO_S + .1, run.LET_GO_S + 1.4), "to start": (0., 1.), "weigh": (0., 4.), "lean back": (0., 3.), "weigh again": (0., 4.), "back": (0., 3.), "go": (0., 15.), "end": (0., 3.),
          "in doubt": (.5, 3.), "+feel table": (0., .5), "slow motion": (0., 1.)}      # s after it began, from and to. In "hold" Enter counts by then and has not been pressed. "go" is the whole motion, "end" the hold after it, "in doubt" the
#   wait for the owner after a thermometer died in the motion
WITHOUT = robot.Limits(numb=NEVER)


def freezes(a, gain, k, limits=robot.Limits(), stages=tuple(STAGES)):
    """The encoder of joint k stands still, once in each of these stages. came: it got that far"""
    from . import calibrate, player, setup
    fault, config, out = sick("freezes", k), setup.mock_config(), []
    spec, known = robot.spec_for(config), ("came", "rule", "after_s")
    for stage in stages:
        r = np.random.default_rng([a, k, 91, list(STAGES).index(stage)])
        s, x = float(r.uniform(*STAGES[stage])), dict(arm=a, gain=gain, joint=k + 1, stage=stage, without=limits is WITHOUT, asked=False)
        if stage == "slow motion":
            phases = [p for p, *_ in calibrate.Excite(spec, player.home(trial.kinematics("stock"))).steps]
            y = slow(a, gain, fault, phases[int(r.integers(len(phases)))], s, limits)
            x.update({n: y[n] for n in known}, off_mm=y["off_mm"])
        elif stage == "+feel table":
            good, _ = trial.tests("spoon", spec)
            y, _ = watch.one(good[int(r.integers(len(good)))], dict(predict.draw(predict.ASSUMED, a), gain=gain), 1000 * a + k, a, predict.OPTIONS["spoon"], f"encoder {k + 1} freezes", stage, s, limits=limits, end_s=12.)
            x.update(came=y["came"], rule=y["rule"], after_s=y["to_stop_ms"] and round(1e-3 * y["to_stop_ms"], 2), off_mm=y["tip_mm"])
        else:
            doubt = stage == "in doubt"
            with mock.patch.object(trial.direct, "__defaults__", (limits,)):
                y, _ = firm.attempt(a, room.then(room.FAULTS["thermometer dead"], fault, s) if doubt else fault, "go" if doubt else stage, float(r.uniform(0., 6.)) if doubt else s, gears=dict(gain=gain), first=True, keys={"The motion is over": (12., "x")})
            x.update({n: y[n] for n in known}, off_mm=y["ran_mm"], asked=y["order"] == "come")
            x["after_s"] = round(x["after_s"] - s, 2) if doubt and x["after_s"] is not None else x["after_s"]
        out.append(x)
    return out


FRICTION, PLAY = (.5, 1., 1.5, 2.), (0., 8.7, 15.)


def job(p):
    """simq entry"""
    out = [start(a, p["gain"], old) for a in p["healthy"] for old in (True, False)]
    out += [start(a, p["gain"], old, kind, k) for a in p["sick"] for kind in ODD for old in ((False,) if kind == "frozen" else (True, False)) for k in range(6)]
    well = [a for a in p["stages"] if firm.attempt(a, gears=dict(gain=p["gain"]), first=True)[0]["rule"] == "key"]        # an arm that some rule stops without a fault shows nothing about the later stages
    stages = [x for n, a in enumerate(well[:p["of"]]) for limits in ([robot.Limits(), WITHOUT] if n < p["without"] else [robot.Limits()]) for k in range(6) for x in freezes(a, p["gain"], k, limits)]
    return dict(p, code=trial.plays_hash(), rows=out, stages_tried=p["stages"], well=well, stages=stages, slow=[slow(a, p["gain"]) for a in p["slow"]], alone=[dict(friction=f, play=g, of=p["draws"], late=alone(p["gain"], f, g, p["draws"])) for f in FRICTION for g in PLAY])


def jobs():
    for gain in (32., 16.):
        yield dict(gain=gain, healthy=list(range(99901, 100001)), sick=list(range(100001, 100011)), slow=list(range(100021, 100033)), stages=list(range(100041, 100053)), of=5, without=2, draws=40)


def table(batch, got):
    done = [g["record"] for g in got if g["status"] == "done"]
    rows = [x for g in done for x in g["rows"]]
    out = dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), code=sorted({g["code"] for g in done}), jobs=[len(done), len(got)], note=" ".join(__doc__.split("\n\n", 2)[2].split()))
    spread = lambda x: [round(float(v), 2) for v in np.quantile(x, (0., .5, .95, 1.))] if len(x) else None
    for g in sorted(done, key=lambda g: -g["gain"]):
        P = f"P {g['gain']:.0f}"
        x = g["alone"]
        out[P] = dict(alone=dict(joints=[1, 2, 3, 4, 5, 6], of=sum(y["of"] for y in x), not_followed_in_5_s=np.sum([y["late"] for y in x], axis=0).tolist(),
                                 by_friction={f"{f}": dict(of=sum(y["of"] for y in x if y["friction"] == f), late=np.sum([y["late"] for y in x if y["friction"] == f], axis=0).tolist()) for f in FRICTION},
                                 by_play={f"{f}": dict(of=sum(y["of"] for y in x if y["play"] == f), late=np.sum([y["late"] for y in x if y["play"] == f], axis=0).tolist()) for f in PLAY}),
                      slow=dict(runs=len(g["slow"]), finished=sum(y["why"] == "done" for y in g["slow"]), stopped_by=[f"{y['rule']}: {y['detail']}" for y in g["slow"] if y["why"] != "done"], stands_s=max((y["stands"][0] for y in g["slow"]), default=None)),
                      stages=dict(arms=len(g["well"][:g["of"]]), arms_that_stopped_without_a_fault=len(g["stages_tried"]) - len(g["well"])))
        for name, without in (("now", False), ("without", True)):
            z = [y for y in g["stages"] if y["came"] and y["without"] == without]
            out[P]["stages"][name] = {s: dict(runs=len(y), stopped_by={str(r): sum(x["rule"] == r for x in y) for r in sorted({x["rule"] for x in y}, key=str)}, after_s=spread([x["after_s"] for x in y if x["after_s"] is not None]), over_3_s=sum(x["after_s"] is None or x["after_s"] > 3. for x in y),
                                              fingertip_off_mm=spread([x["off_mm"] for x in y]), asked_for_a_hand=sum(x["asked"] for x in y)) for s in dict.fromkeys(x["stage"] for x in z) if (y := [x for x in z if x["stage"] == s])}
        for old in (True, False):
            x = [y for y in g["rows"] if y["old"] == old and not y["kind"]]
            bad = [y for y in x if y["rule"] != "key"]
            here = out[P]["before" if old else "now"] = dict(
                healthy=len(x), stopped=len(bad), by={r: sum(y["rule"] == r for y in bad) for r in sorted({y["rule"] for y in bad})}, joints_that_did_not_follow=[sum(j in y["unproved"] for y in bad) for j in range(1, 7)],
                followed_after_s=spread([y["proved_s"] for y in x if y["proved_s"]]), forearm_swings_mm=spread([y["swings_mm"][0] for y in x if y["swings_mm"]]), fingertip_swings_mm=spread([y["swings_mm"][1] for y in x if y["swings_mm"]]),
                widest_mrad=np.max([y["widest_mrad"] for y in x], axis=0).tolist() if x else None)
            for kind in ODD:
                z = [y for y in g["rows"] if y["old"] == old and y["kind"] == kind]
                if z:
                    here[kind] = dict(runs=len(z), motion_began=sum(y["began"] for y in z), fingertip_off_mm=spread([y["ran_mm"] for y in z])) | (dict(after_s=spread([y["after_s"] for y in z if y["after_s"]])) if kind == "freezes" else {})
    return out


def alone(gain, friction, play, n, seconds=5.):
    """-> how many of n draws of each joint had not followed the trembling of before by then. Motor and output shaft with the play of the gears between them, the encoder behind it"""
    from .simbus import DT, Published
    swing, load, inertia = np.array([12., 15.5, 14.8, 12., 17.7, 12.2]) * 1e-3, np.array([0., .2, 1.22, -.19, .02, -.01]), np.array([.12, .12, .06, .02, .018, .013])      # rad, chosen at the start pose; N m and kg m^2, by the model
    r, late = np.random.default_rng([int(gain), int(10 * friction), int(10 * play), 88]), np.zeros(6, int)
    for _ in range(n):
        c = {k: r.uniform(*predict.ASSUMED[k]) for k in ("big_Nm", "gear_load", "delay_ms", "read_ms")}
        s = Published(np.arange(7) < 3, friction, gain, c["big_Nm"], c["gear_load"], play, 1.)
        cycle, q, v, point, rate, goal, coming = max(.04, 1e-3 * c["read_ms"] + .004), np.zeros(7), np.zeros(7), np.zeros(7), np.zeros(7), np.zeros(7), []
        g, m, a = np.r_[load, 0.], np.r_[inertia, .02], np.r_[swing, 0.]
        felt, stood, proved, told = np.zeros(7), np.zeros(7), np.zeros(7), 0.
        for i in range(int(seconds / DT)):
            t = i * DT
            if t >= told:
                told += cycle
                seen = np.round(q * 651.9) / 651.9
                went = np.abs(seen - felt) > 2.5 / 651.9
                proved += np.where(went & (t > .5), np.minimum(stood + cycle, .1), 0.)
                stood, felt = np.where(went, 0., stood + cycle), np.where(went, seen, felt)
                coming.append((t + 1e-3 * c["delay_ms"], np.round(a * 2. / np.pi * np.arcsin(np.sin(2. * np.pi * max(0., t - .4) / .4)) * 651.9) / 651.9))
            while coming and coming[0][0] <= t:
                goal = coming.pop(0)[1]
            gap = goal - point
            rate += np.clip(np.sign(gap) * np.minimum(.86, np.sqrt(2. * 7.7 * np.abs(gap))) - rate, -7.7 * DT, 7.7 * DT)      # speed and acceleration that the bridge allows a servo
            point = np.where(np.abs(rate * DT) > np.abs(gap), goal, point + rate * DT)
            push = s.torque(point - np.round(q * 651.9) / 651.9, q, v, .6, True)
            v = v + DT * (push - g) / m
            q = q + DT * v
        late += proved[:6] < .5
    return late.tolist()


if __name__ == "__main__":
    if sys.argv[1:] == ["jobs"]:
        print("\n".join(json.dumps(j) for j in jobs()))
    elif sys.argv[1:] and not sys.argv[1].startswith("-"):
        from simq import store
        print(json.dumps(table(sys.argv[1:], [g for b in sys.argv[1:] for g in store.results(b)]), indent=1))
    else:
        raise SystemExit(__doc__)
