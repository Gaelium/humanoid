"""Does a healthy servo follow the trembling, and does a sick one?

    python -m arm.shake jobs > FILE
    python -m simq submit --track pkg4 --batch NAME --entry arm.shake:job --jobs FILE
    python -m arm.shake NAME... > arm/results/shake.json

Made-up arms whose servos are drawn as others have measured them (simbus.Published, predict.ASSUMED, sources: arm/sources.json, "servo loop"), once with the P value of the factory, 32, and once with the 16 that the
software of the arm's kit writes. "before" is the trembling as it was at d5b571a: 12 to 22 mrad, never more, and a reading had followed once it changed by more than 2 ticks, in 5 s. "now" grows it (robot.Limits.grows),
wants more than 4 ticks to and fro, and has 6 s. Only this and the count of robot.Limits.numb are put back for "before"; every other rule acts in both.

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

A second table asks of the same arms, one by one, what changed when a reading had to move with its goal and not only to move (robot.Limits.alike, lone and roll, 26 December 2026):

    python -m arm.shake pairs > FILE        entry arm.shake:pairs, arms that nobody used before
    python -m arm.shake pairs NAME... > arm/results/alike.json

before      the program of a28ed60, now: as it is. gears: drawn as above, or friction at twice the bench value on all of them
start, hand, slow, try      healthy arms: a start that nobody holds, up to the first half second of the motion, one with a made-up hand on the arm for 1 to 12 s, the slow motion, a whole try. stopped: a rule ended it
sick        whoever starts the arm waits 3 s before Enter, 9 s after the torque came on, and the encoder of one joint fails as the torque comes on ("early": it freezes 0.5 to 2 s later)
roll        the wrist roll's encoder fails in the slow motion: as the torque comes on, in the way to the first pose, and while that joint moves alone. turned_deg: how far it really turned away from its goal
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
EARLIER = dict(lone=np.inf, alike=(1.6, -9., .012, .05, 1.1), away=(np.inf, 1.6, .007, .5, .4, .3), roll=np.pi)     # robot.Limits as they were at a28ed60: every reading that changes passes for one that follows
WORSE = ("flickers by 3", "flickers by 4", "creeps", "frozen", "early", "shows 50")
MOMENTS = (("hold", 0.), ("move:0", 2.), ("ramp:5:0.1:0", .3))


def sick(kind, k):
    """A fault for firm.attempt: what the encoder of joint k (0 to 5) shows from now on, to whoever reads it and to the servo itself"""
    def fault(bus, r):
        if kind.startswith("shows"):
            place, true, share = bus.angles()[k], bus.angles, .01 * int(kind.split()[1])

            def angles():
                q = true()
                q[k] = place + share * (q[k] - place)
                return q
            bus.angles = angles
            return
        bus.stick([next(i for i, (n, _) in bus.map.items() if n == k)])
        if kind not in ("frozen", "freezes", "early"):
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
    eyes, cycle, far = watch.Eyes(run.Held(calibrate.Excite(arm.spec, q0), arm, watch.Hands(arm), q0), arm, bus, fault, phase, s), arm._cycle, [0.]

    def cycled(command):
        cycle(command)
        far[0] = max(far[0], abs(bus.d.qpos[bus.qa][5] - arm.goal[5]))       # how far the wrist roll really is from its goal
    arm._cycle = cycled
    why = play.run(arm, eyes)
    arm.close()
    out = dict(arm=a, gain=gain, why=why, rule=arm.rule, detail=arm.why[1], seconds=round(arm.reading.t, 1), stands=eyes.stands)
    return dict(out, came=eyes.at is not None, after_s=eyes.at and round((arm.held_at or arm.stopped_at) - eyes.at, 2), off_mm=round(1e3 * eyes.tip_m), turned_deg=round(float(np.degrees(far[0])), 1)) if fault else out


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


def pair(p, a, gain, old):
    """One run of each kind that p asks for, on arm a: with the program of a28ed60 or with the one of now"""
    limits, gears = dataclasses.replace(robot.Limits(), **(EARLIER if old else {})), dict(gain=gain, **p.get("gears", {}))
    row, wait = lambda x, names, **more: dict({n: x[n] for n in ("rule", "detail", *names)}, arm=a, gain=gain, old=old, **more), {"Enter starts the motion now": (3., "enter")}
    with mock.patch.object(trial.direct, "__defaults__", (limits,)):
        if p["do"] == "start":
            yield row(firm.attempt(a, gears=gears, first=True, keys=wait, until="to start")[0], ("stage", "proved_s"))
        elif p["do"] == "hand":
            r = np.random.default_rng([a, 89])
            hand = dict(firm.drawn(r), **{"for": float(r.uniform(1., 12.))})
            yield row(firm.attempt(a, hand=hand, gears=gears, first=True, keys={"Enter starts the motion now": (max(1.5, hand["for"] - run.LET_GO_S + 1.5), "x")})[0], ("stage",), hand=hand)
        elif p["do"] == "slow":
            yield row(slow(a, gain, limits=limits), ("stands", "seconds"))
        elif p["do"] == "try":
            from . import setup
            o = trial.OBJECTS[a % 3]
            good, _ = trial.tests(o, robot.spec_for(setup.mock_config()))
            yield row(watch.one(good[int(np.random.default_rng([a, 90]).integers(len(good)))], dict(predict.draw(predict.ASSUMED, a), **gears), 1000 * a, a, predict.OPTIONS.get(o, {}), limits=limits)[0], ("object", "worked", "phase", "stands"))
        else:
            for kind in p["kinds"]:
                if p["do"] == "roll":
                    for phase, s in MOMENTS:
                        yield row(slow(a, gain, lambda bus, _: sick(kind, 5)(bus, np.random.default_rng([a, 92])), phase, s, limits), ("came", "after_s", "off_mm", "turned_deg"), kind=kind, moment=phase)
                    continue
                for k in range(6):
                    s = float(np.random.default_rng([a, k, 93]).uniform(.5, 2.)) if kind == "early" else 0.
                    x = firm.attempt(a, sick(kind, k), s=s, gears=gears, first=True, keys=wait, until="to start")[0]
                    yield row(x, ("came", "after_s", "began"), off_mm=x["ran_mm"], kind=kind, joint=k + 1)


def pairs(p):
    """simq entry. do: start, hand, slow, try, sick or roll; arms, gains; gears: more of simbus.GEARS; kinds: of fault"""
    return dict(p, code=trial.plays_hash(), rows=json.loads(json.dumps([x for a in p["arms"] for gain in p.get("gains", (32., 16.)) for old in (True, False) for x in pair(p, a, gain, old)], default=float)))


def paired():
    """First the lists that take long"""
    several = lambda first, n: list(range(first, first + n))
    yield from (dict(do="try", arms=several(a, 7)) for a in (112001, 112008, 112015))
    yield from (dict(do="slow", arms=several(a, 12)) for a in (112101, 112113, 112125))
    yield from (dict(do="roll", arms=several(a, 2), kinds=("flickers by 3", "flickers by 4", "creeps", "frozen")) for a in (112301, 112303))
    yield from (dict(do="sick", arms=several(112201, 6), kinds=k) for k in (WORSE[:3], WORSE[3:]))
    yield dict(do="hand", arms=several(112401, 40))
    yield from (dict(do="start", arms=several(a, n), gears=g) for a, n, g in ((112701, 100, dict(friction_scale=2.)), (112501, 60, {})))


def compared(batch, got):
    done, out = [g["record"] for g in got if g["status"] == "done"], {}
    spread = lambda x: [round(float(v), 2) for v in np.quantile(x, (0., .5, .9, 1.))] if len(x) else None
    for g in done:
        for x in g["rows"]:
            twice = ", friction 2" if g.get("gears", {}).get("friction_scale") == 2. else ""
            name = f"{g['do']}{twice}" + (f", {x['kind']}" if "kind" in x else "") + (f", {x['moment']}" if "moment" in x else "")
            out.setdefault(name, {}).setdefault(f"P {x['gain']:.0f}", {}).setdefault("before" if x["old"] else "now", []).append(x)
    for name, by in out.items():
        for P, both in by.items():
            for when, x in both.items():
                stopped = [y for y in x if y["rule"] not in (None, "key")]
                y = dict(runs=len(x), stopped=len(stopped), by={r: sum(z["rule"] == r for z in stopped) for r in sorted({z["rule"] for z in stopped})})
                if "off_mm" in x[0]:
                    y.update(after_s=spread([z["after_s"] for z in stopped if z["after_s"] is not None]), fingertip_off_mm=spread([z["off_mm"] for z in x]), over_200_mm=sum(z["off_mm"] > 200 for z in x), over_100_mm=sum(z["off_mm"] > 100 for z in x))
                else:
                    y["arms"] = sorted({z["arm"] for z in stopped})
                if "turned_deg" in x[0]:
                    y["turned_deg"] = spread([z["turned_deg"] for z in x])
                if "worked" in x[0]:
                    y["worked"] = sum(z["worked"] for z in x)
                both[when] = y
    return dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), code=sorted({g["code"] for g in done}), jobs=[len(done), len(got)], note="See arm/shake.py, second table. Quantiles: 0, 50, 90 and 100 percent.", **out)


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
    names = [x for x in sys.argv[1:] if x != "pairs"]
    if sys.argv[1:] in (["jobs"], ["pairs"]):
        print("\n".join(json.dumps(j) for j in (jobs() if names else paired())))
    elif names and not names[0].startswith("-"):
        from simq import store
        print(json.dumps((table if names == sys.argv[1:] else compared)(names, [g for b in names for g in store.results(b)]), indent=1))
    else:
        raise SystemExit(__doc__)
