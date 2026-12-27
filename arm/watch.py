"""How good the arm's own watches are: how often they stop a good try, and how soon they notice what goes wrong quietly.

    python -m arm.watch jobs good|now|pace|clock|quiet|rules > FILE;  python -m simq submit --track pkg4 --batch NAME --entry arm.watch:job --jobs FILE
    python -m arm.watch NAME... > arm/results/watch.json             (that of "now": arm/results/good.json)

arm/results/watch.json is of 24 December 2026, from before simbus.Published: its arms have the older, stiffer servos, and their trembling did not grow yet. "now" is ordinary arms with servos as others measured them, and the same arms with the older ones.

"good": tries without any fault on mock arms, the way the owner starts them (arm.run.Held), plain ones as arm/predict.py draws them and worse ones (HARD).
"pace": the same at seven cycle times, with load noise up to 0.05 of full scale. "clock": the same behind the real bridge, on the wall clock. A stop there is needless, except when the simulator
says that a servo really pushed beyond the limit ("hit": mostly the plate's rack or its rim). "rules": one cause for every rule of arm.robot.RULES, and how far the fingertip comes down while the
arm holds still for WAIT_S and in the 1.5 s after its torque went off, with nobody there to catch it.
"quiet": one fault of QUIET at one of its moments. "to_stop_ms" counts from the fault to the loop's stop, "tip_mm" is how far the
fingertip was then, or on the way there, from where the goals wanted it. With "press" the spoon lies on a table 12 mm higher than the arm believes
and it does not feel for it, in the place of somebody's hand, and the peak force on the table counts. Time is made up here; arm/faults.py measures on the clock behind the real bridge.
"""
from dataclasses import replace
from functools import lru_cache
import json
import os
from pathlib import Path
import sys
import tempfile

import numpy as np

from rig import play
from . import player, predict, robot, run, setup, trial
from .mockbridge import rows
from .robot import TAG

HARD = {                    # arms worse than the forecast believes in: each differs in one thing from what predict.draw gives
    "slippery": dict(mu_scale=.5), "late": dict(delay_ms=130., load_noise=.05), "stiff": dict(friction_scale=3.5),
}
OLDER = {"older servos": dict(gain=0.)}      # the servo model from before simbus.Published: what of a change is the servos' and what the program's?
REST, MOVE = (("hold", 1.6), ("close", .2), ("close", 1.2), ("grip", .1), ("end", 1.2)), (("approach", .5), ("carry", .4), ("lower", .2))      # phase and s after its begin; "grip": the jaw
#   has met something and nothing trembles, "end": the arm waits for the owner's hand
WAIT_S = 20.                # how long the owner lets the arm of "rules" wait
CAUSES = {                  # what makes each rule of arm.robot.RULES speak
    "load": lambda b, a: b.inject_fault("overload", [2]), "temperature": lambda b, a: b.inject_fault("thermal", [3]), "volts": lambda b, a: setattr(b, "volts", 7.),
    "silent": lambda b, a: setattr(b, "mute", {2}), "settings": lambda b, a: b.restart(5), "limits": lambda b, a: setattr(b, "shift", {5: 1500}),
    "follow": lambda b, a: setattr(b, "shift", {3: 300}), "stuck": lambda b, a: b.stick([1]), "frozen": lambda b, a: b.stick([3]), "command": lambda b, a: absurd(a), "late": lambda b, a: a.clock.sleep(.5),
    "key": lambda b, a: a.key(), "same": lambda b, a: setattr(b, "unloaded", True), "lying": lambda b, a: (setattr(b, "unloaded", True), heavy(b)), "weighed": lambda b, a: setattr(b, "scaled", .5),
    "thermometer": lambda b, a: setattr(b, "cold", {3}),
}
QUIET = {
    "rule lying, press": (lambda b, a: setattr(b, "unloaded", True), (("reach", 0.),)),       # CAUSES makes the arm heavy instead, which does as an alarm but not to see how far it sinks
    **{f"rule {k}": (f, (("weigh", .1),) if k == "weighed" else (("close", 1.2), ("carry", 2.)) if k == "frozen" else (("approach", .5), ("carry", .4))) for k, f in CAUSES.items() if k != "lying"},
    **{f"encoder {j} freezes": (lambda b, a, j=j: b.stick([j]), (*REST, *MOVE)) for j in range(1, 8)},
    "loads dead": (lambda b, a: setattr(b, "unloaded", True), (("hold", 1.6), *MOVE)), 
    "loads halved from the start": (lambda b, a: setattr(b, "scaled", .5), (("hold", 0.),)), **{f"load of servo {j} halved from the start": (lambda b, a, j=j: setattr(b, "scaled", {j: .5}), (("hold", 0.),)) for j in (2, 3, 5)},
    "loads halve on the way": (lambda b, a: setattr(b, "scaled", .5), MOVE),
    "loads stuck": (lambda b, a: setattr(b, "same", True), (("hold", 1.6), *MOVE)),
    "loads dead, press": (lambda b, a: setattr(b, "unloaded", True), (("reach", 0.),)), "loads halve on the way, press": (lambda b, a: setattr(b, "scaled", .5), (("reach", 0.),)),
    "loads stuck, press": (lambda b, a: setattr(b, "same", True), (("reach", 0.),)), "nothing, press": (lambda b, a: None, (("reach", 0.),)),
    "laptop sleeps": (lambda b, a: asleep(b, a, 10.), (("hold", 1.6), ("carry", .4))), "servo 3 says 0 C": (lambda b, a: setattr(b, "cold", {3}), (("approach", .5), ("carry", .4))),
    **{f"{what}, every {n}": (lambda b, a, do=do, n=n: (setattr(b, "every", n), do(b)), (("carry", .4),)) for n in (2, 3) for what, do in {
        "overload": lambda b: b.inject_fault("overload", [2]), "heat": lambda b: b.inject_fault("thermal", [3]), "low voltage": lambda b: setattr(b, "volts", 7.),
        "servo 2 silent": lambda b: setattr(b, "mute", {2})}.items()},
}


def absurd(arm):
    cycle = arm._cycle
    arm._cycle = lambda c: cycle(replace(c, q={TAG: np.full(6, 9.)}))


def heavy(bus):
    """Everything weighs 2.6 times as much, as if something hung on the arm"""
    bus.m.opt.gravity[2] *= 2.6


def asleep(bus, arm, seconds):
    """The servos go on, and no clock of the program does."""
    bus.clock = lambda c=bus.clock: c() + seconds
    arm.asleep = lambda: seconds


PACES = (27., 30., 36., 43., 56., 71., 141.)            # ms per cycle
NOISE = [.005, .05]                                     # share of full scale


class Hands:
    """The owner lets go, and presses Enter two seconds after it counts. (All of arm/results was made before 25 December 2026, when Enter counted at once: 2 s after torque came on.)"""

    def __init__(self, arm, wait=run.LET_GO_S + 2.):
        self.arm, self.wait_s, self.enter = arm, wait, self
        self.t = None

    def wait(self):
        self.t = self.arm.clock()

    def is_set(self):
        return self.arm.clock() - self.t > self.wait_s


class Eyes:
    """Around the whole of a try: keeps every reading beside the goals, sees where the true fingertip is, and causes the fault."""

    def __init__(self, inner, arm, bus, fault=None, phase=None, delay=0.):
        """bus: the simulated one, or None behind the bridge, where nobody sees it"""
        self.inner, self.arm, self.bus, self.fault, self.phase, self.delay = inner, arm, bus, fault, phase, delay
        self.rows, self.phases, self.since, self.at, self.tip_m, self.high = [], [], None, None, 0., []
        self.stands = 0., None                      # the longest that the reading of a joint stood still by arm/robot.py's own clock (Limits.numb), and in which phase
        if bus:
            watch = bus.watch

            def seen():
                """20 times per second: how high the true fingertip is, also while the arm waits for a hand or falls"""
                watch()
                self.high.append((bus.t0 + bus.d.time, self.tip(bus.d.qpos[bus.qa[:6]])[2]))
            bus.watch = seen

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def fell(self, a, b):
        """mm by which the fingertip came down between two times"""
        z = [h for t, h in self.high if a - .05 <= t <= b]
        return round(1e3 * (z[0] - min(z)), 1) if z else None

    def tip(self, q):
        p, R = self.arm.kin[TAG].fk(q)
        return p + self.arm.kin[TAG].finger[1] * R[:, 0]

    def look(self, r, phase):
        a = self.arm
        self.stands = max(self.stands, (round(float(np.where(a.proved >= a.limits.proven[1], a.numb, 0.).max()), 2), phase), key=lambda x: x[0])
        if self.at is not None:
            true = self.bus.d.qpos[self.bus.qa[:6]] + self.bus.zero[:6]
            self.tip_m = max(self.tip_m, float(np.linalg.norm(self.tip(true) - self.tip(a.goal[:6]))))
        elif self.fault and (phase == "close" and a.grip_at is not None if self.phase == "grip" else phase == self.phase):
            self.since = r.t if self.since is None else self.since
            if r.t - self.since >= self.delay:
                self.at = a.clock()
                self.fault(self.bus, a)
        goal = a.goal if a.state == "enabled" and a.writes else np.zeros(7)
        self.rows.append([r.t, r.age, r.fresh, *a.raw, *r.load[TAG], r.jaw_load[TAG], r.jaw[TAG], *goal, *a.trim])
        self.phases.append(phase)

    def step(self, r):
        c = self.inner.step(r)
        if c is not None:
            self.look(r, c.phase)
        return c


class Nothing:
    """A motion that is over as soon as the arm has weighed itself"""
    outcome = "finished"

    def step(self, r):
        return None


@lru_cache(maxsize=4)
def calibrated(condition, arm_seed, limits):
    """What the load readings of this arm said at its slow motion: a weighing of its own, with other noise. condition: as JSON"""
    config, (world, _) = setup.mock_config(), trial.scene(dict(object="block", pick="P1", goal="P2", turn=90), json.loads(condition), 1000 * arm_seed + 900, trial.nominal_sheet(), arm_seed)
    kin = trial.kin_for(robot.spec_for(config))
    arm, _ = trial.direct(config, world, player.home(kin), limits)
    held = run.Held(Nothing(), arm, Hands(arm), player.home(kin))
    play.run(arm, held)
    arm.close()
    return {str(i): x["scale"] for i, x in held.scales.items()}


def attempt(test, condition, seed, arm_seed, options, fault=None, phase=None, delay=0., end_s=3., limits=robot.Limits(), folder=None):
    """One try as the owner starts it, with the waiting for their hand at the end: on made-up time, or with a folder on the wall clock behind the real bridge.
    -> (eyes, robot, what the simulator saw of the object, controller, why)"""
    config, sheet = setup.mock_config(), trial.nominal_sheet()
    config.profile["loadScale"] = calibrated(json.dumps({k: v for k, v in condition.items() if k != "low_mm"}), arm_seed, limits)
    world, at = trial.scene(test, condition, seed, sheet, arm_seed)
    c = player.make(at, robot.spec_for(config), {TAG: trial.kin_for(robot.spec_for(config))}, **options)
    q0 = c.segs[0].path[0]
    arm, bus = trial.direct(config, world, q0, limits) if folder is None else trial.mock(config, world, q0, folder, limits)
    arm.trims = not c.level
    eyes = Eyes(run.Held(c, arm, Hands(arm), q0), arm, None if folder else bus, fault, phase, delay)

    def hold(a):
        """arm.run.hold, with somebody who comes after end_s"""
        t, step = a.clock(), a.step

        def watched(command):
            r = step(command)
            eyes.look(r, "end")
            if a.clock() - t > end_s:
                a.key()
            return r
        a.step = watched
        run.hold(a)
    arm.hold, arm.comes = hold, end_s
    try:
        why = play.run(arm, eyes)
        if folder is None:
            arm.clock.sleep(1.5)                    # nobody catches it: how far does it fall?
            bus.advance()
            truth = list(bus.rows)
        else:
            truth = rows(bus.truth)
    finally:
        arm.close()
        if folder is not None:
            bus.stop()
    return eyes, arm, truth, c, why


def one(test, condition, seed, arm_seed, options, name=None, phase=None, delay=0., **how):
    fault = QUIET[name][0] if name else None
    eyes, arm, truth, c, why = attempt(test, dict(condition, **(dict(low_mm=12.) if name and "press" in name else {})), seed, arm_seed, options, fault, phase, delay, **how)
    stop, detail = arm.why[:2]
    ended = why in ("done", "owner_key") and stop in ("done", "owner_key")          # the owner's hand came and they pressed a key: no watch did it
    over = ended and c.outcome == "finished"
    row = dict(object=test["object"], arm=arm_seed, stop="done" if ended else stop, rule=None if ended and not name else arm.rule, detail="" if ended else detail, outcome=c.outcome, phase=eyes.phases[-1] if eyes.phases else None, seconds=round(arm.reading.t, 1), cycle_ms=arm.beat_ms(),
               scales={i: x["scale"] for i, x in eyes.scales.items()}, stands=eyes.stands)
    if row["stop"] != "done" or name and name.startswith("rule "):
        row["pushed"] = max((r["load"] for r in truth if arm.stopped_at - .4 <= r["t"] <= arm.stopped_at + .06), default=0.)          # the true load: did it stand against something?
        row.update(held=arm.held_at is not None, held_mm=None if arm.held_at is None else eyes.fell(arm.held_at, arm.stopped_at), fell_mm=eyes.fell(arm.stopped_at, arm.stopped_at + 1.5))
    if name:
        hit = [r["table"] for r in truth if r["on"] and eyes.at is not None and r["t"] >= eyes.at]
        row.update(fault=name, moment=phase, came=eyes.at is not None, noticed=not over, to_stop_ms=None if over or eyes.at is None else round(1e3 * ((arm.held_at or arm.stopped_at) - eyes.at)),
                   tip_mm=round(1e3 * eyes.tip_m), table_N=max(hit, default=0.))
    else:
        row["worked"] = trial.judge(test["object"], truth, trial.place(test, trial.nominal_sheet())["goal"], [(arm.t0 + p, arm.t0 + q) for p, q in c.touches])[0] and over
    return row, eyes


def job(p):
    """simq entry. p: arms; objects, tries of each arm, hard: name in HARD or null; or faults: names in QUIET, each at all its moments on every arm. trace: keep the readings.
    cycle_ms: at this cycle; above the program's own one only slow servos can bring it about. clock: behind the bridge, on the wall clock. noise: least and most noise of the load readings"""
    how, pace = {}, p.get("cycle_ms")
    if pace:
        how["limits"] = robot.Limits(period_s=min(1e-3 * pace, robot.Limits.period_s), cycle_s=(0., 1.))
    out, good = [], {o: trial.tests(o, robot.spec_for(setup.mock_config()))[0] for o in p.get("objects", ("block", "spoon"))}
    for n, arm in enumerate(p["arms"]):
        condition = dict(predict.draw(predict.ASSUMED, arm), **{**HARD, **OLDER}.get(p.get("hard"), {}))
        if "noise" in p:
            condition["load_noise"] = float(np.random.default_rng([arm, 79]).uniform(*p["noise"]))
        what = [(name, phase, delay) for name in ([k for k in QUIET if k.startswith("rule ") == (p["faults"] == "rules")] if p["faults"] in ("all", "rules") else p["faults"]) for phase, delay in QUIET[name][1]] if "faults" in p else [()] * p["tries"]
        for i, fault in enumerate(what):
            o = "spoon" if fault and "press" in fault[0] else list(good)[(n + i * ("faults" not in p)) % len(good)]
            test = good[o][int(np.random.default_rng([arm, i, 78]).integers(len(good[o])))]
            if pace:
                condition["read_ms"] = pace - 3. if pace > 1e3 * robot.Limits.period_s else min(condition["read_ms"], pace - 4.)
            if p.get("clock"):
                with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
                    row, eyes = one(test, condition, 1000 * arm + i, arm, predict.OPTIONS.get(o, {}), folder=tmp)
            else:
                row, eyes = one(test, condition, 1000 * arm + i, arm, {} if fault and "press" in fault[0] else predict.OPTIONS.get(o, {}), *fault, **how, **(dict(end_s=WAIT_S) if p.get("faults") == "rules" else {}))
            if p.get("trace"):
                file = Path(os.environ["SIMQ_OUT"]) / f"{arm}-{i}.npz"
                np.savez_compressed(file, rows=np.array(eyes.rows, float), phases=np.array(eyes.phases))
                row["trace"] = str(file)
            out.append(dict(row, i=i, test=test))
    return dict(p, code=trial.plays_hash(), rows=json.loads(json.dumps(out, default=float)))


def jobs(kind):
    """good: 120 ordinary arms with three tries each and 36 of every worse kind; pace: 20 arms with three tries each at every cycle time; clock: 24 arms, three tries each; quiet: every fault at every
    moment on 15 arms; rules: every rule at two moments on 10 arms. New arms, none was used to set a number."""
    all_ = dict(tries=3, objects=list(trial.OBJECTS))
    if kind == "now":
        yield from (dict(all_, arms=list(range(92201, 92231)), **more) for more in ({}, dict(hard="older servos")))
    elif kind == "good":
        yield from (dict(all_, arms=list(range(a, a + 30))) for a in range(92001, 92121, 30))
        yield from (dict(all_, arms=list(range(a, a + 12)), hard=k) for a, k in zip((93001, 93101, 93201), HARD))
    elif kind == "pace":
        yield from (dict(all_, arms=list(range(a, a + 10)), cycle_ms=c, noise=NOISE) for c in PACES for a in (95001, 95011))
    elif kind == "clock":
        yield from (dict(all_, arms=list(range(a, a + 6)), clock=True, noise=NOISE) for a in range(96001, 96025, 6))
    elif kind == "rules":
        yield from (dict(arms=list(range(a, a + 5)), faults="rules") for a in (97001, 97006))
    else:
        yield from (dict(arms=list(range(a, a + 5)), faults="all") for a in range(94001, 94016, 5))


def summary(batch, got):
    """What the batches say. needless: good tries that a rule stopped although no servo really pushed beyond the limit; hit: stops in which one did. stands_s: the longest that the reading of any
    joint stood still (robot.Limits.numb ends a try at the second or third of its numbers). noticed: faults after which a rule stopped the arm
    before the owner's hand came. holds_mm, falls_mm: how far the fingertip came down while the arm waited, and after its torque went off"""
    done = [g for g in got if g["status"] == "done"]
    rows = [dict(r, hard=g["record"].get("hard"), clock=g["record"].get("clock", False), pace=g["record"].get("cycle_ms")) for g in done for r in g["record"]["rows"]]
    out = dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), code=sorted({g["record"]["code"] for g in done}), jobs=[len(done), len(got)],
               note="Mock arms, on made-up time but for \"clock\". to_stop_ms: median and longest time from the fault to the loop's stop, or to its holding still. tip_mm: median and largest distance of the fingertip from "
                    "where the goals wanted it, unnoticed faults too. table_N: highest force on the table.", good={}, pace={}, clock={}, rules={}, quiet={})
    middle = lambda x: [round(float(np.median(x))), round(max(x))] if x else None
    for r in rows:
        if "fault" not in r:
            where = out["pace"].setdefault(f"{r['pace']:g}", {}) if r["pace"] else out["clock"] if r["clock"] else out["good"].setdefault(r["hard"] or "ordinary", {})
            o = where.setdefault(r["object"], dict(tries=0, worked=0, needless=0, hit=0, why={}))
            stopped = r["stop"] != "done"
            hit = stopped and r["pushed"] >= robot.Limits.max_load
            o["tries"], o["worked"], o["needless"], o["hit"] = o["tries"] + 1, o["worked"] + r["worked"], o["needless"] + (stopped and not hit), o["hit"] + hit
            if "stands" in r:
                o["stands_s"] = max(o.get("stands_s", 0.), r["stands"][0])
            if stopped:
                o["why"][f"{r['rule']}, {r['phase']}"] = o["why"].get(f"{r['rule']}, {r['phase']}", 0) + 1
    for k in ("pace", "clock"):
        b = [r["cycle_ms"] for r in rows if "fault" not in r and r["cycle_ms"] and (r["pace"] if k == "pace" else r["clock"])]
        if b and k == "clock":
            out["clock_cycle_ms"] = dict(median=round(float(np.median([x[0] for x in b])), 1), longest=round(max(x[2] for x in b), 1))
    for name, moment in dict.fromkeys((r["fault"], r["moment"]) for r in rows if "fault" in r):
        x = [r for r in rows if (r.get("fault"), r.get("moment")) == (name, moment) and r["came"]]
        if name.startswith("rule "):
            rule, held = name[5:].split(",")[0], [r for r in x if r.get("held")]
            out["rules"].setdefault(rule, dict(does=robot.RULES[rule][0]))[moment] = dict(
                came=len(x), stopped_by={str(k): sum(r["rule"] == k for r in x) for k in dict.fromkeys(r["rule"] for r in x)}, held=len(held), holds_mm=middle([r["held_mm"] for r in held]),
                falls_mm=middle([r["fell_mm"] for r in x if r.get("fell_mm") is not None]))
            continue
        out["quiet"].setdefault(name, {})[moment] = dict(came=len(x), noticed=sum(r["noticed"] for r in x), to_stop_ms=middle([r["to_stop_ms"] for r in x if r["noticed"]]), tip_mm=middle([r["tip_mm"] for r in x]), table_N=round(max((r["table_N"] for r in x), default=0.), 1))
    return out


if __name__ == "__main__":
    if sys.argv[1:2] == ["jobs"] and sys.argv[2:] in ([k] for k in ("good", "now", "pace", "clock", "quiet", "rules")):
        print("\n".join(json.dumps(j) for j in jobs(sys.argv[2])))
    elif len(sys.argv) > 1 and sys.argv[1] != "jobs":
        from simq import store
        print(json.dumps(summary(sys.argv[1:], [g for b in sys.argv[1:] for g in store.results(b)]), indent=1))
    else:
        raise SystemExit(__doc__)
