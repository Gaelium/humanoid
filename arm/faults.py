"""Every fault must stop the loop: one injected fault per try, before the grasp, while carrying, before the release.

    python -m simq smoke --entry arm.faults:job --params '{"kinds": ["hang"], "moments": ["carrying"]}'
    python -m arm.faults > FILE; python -m simq submit --track pkg4 --exclusive --batch NAME --entry arm.faults:job --jobs FILE
    python -m arm.faults NAME > arm/results/faults.json         after the batch

The mock arm runs behind the real bridge code in its own process, on the wall clock. Times are measured on the
machine's monotonic clock, which both processes share: from the injection to the loop's stop, and to the bus
event "torque off". What the loop reported about torque is compared with what the bus did:

    report True     the bridge confirmed torque off, and the bus log must agree
    report False    the bridge said the bus call failed, and the bus log must still show torque on
    report None     nobody could know, for example because a servo is silent, and the owner was told to cut the power
"""
import hashlib
import json
import os
from pathlib import Path
import socket
import sys
import tempfile
import time

import numpy as np

from rig import record
from . import robot, setup, stopkey, trial
from .mockbridge import FILE_FAULTS, torque_off

# fault -> (stop reason expected, what the loop may truthfully say about torque)
KINDS = {
    "thermal": ("overtemp", (True,)), "overload": ("overload", (True,)), "mute": ("lost_messages", (None,)), "deaf": ("overload", (True,)),
    "stuck": ("overload", (True,)), "volts": ("low_voltage", (True,)), "restart": ("servo_restart", (True,)),
    "readback": ("joint_limit", (True,)), "command_limit": ("joint_limit", (True,)), "command_nan": ("joint_limit", (True,)),
    "deadman": ("deadman", (True,)), "owner_key": ("owner_key", (True,)), "owner_key_loop_stuck": ("owner_key", (True,)),
    "buserror": ("bus_error", (False,)), "hang": ("bus_hang", (None,)), "freeze": ("bus_hang", (None,)),
    "kill": ("disconnect", (None,)), "disconnect": ("disconnect", (None,)),
    "encoder": ("overload", (True,)), "loads_dead": ("bad_reading", (True,)), "cold": ("bad_reading", (True,)), "overload_every_third": ("overload", (True,)),      # the quiet ones; arm/watch.py has more
}
HOLDS = dict(loads_dead="lying", cold="thermometer")      # the kinds that are doubt, not danger, and a rule of arm/robot.py that finds them
WAIT_S = 3.                 # until somebody presses a key while the arm holds still; arm.robot.ArmRobot.comes
MOMENTS = {"before_grasp": ("reach", .2), "carrying": ("carry", .4), "before_release": ("lower", .4)}
BOUND_S = .7                # bimanual-fold's bound for a fault to torque off its arms (real/loop/bridges.py)
STUCK_S = .9
SLOW_S = dict(deadman=BOUND_S + STUCK_S, owner_key_loop_stuck=BOUND_S + STUCK_S, deaf=3., stuck=3., encoder=3., loads_dead=3.)     # to the loop's stop: a stuck loop
                            # cannot report before it wakes; a deaf servo or a frozen reading shows only once its goal has moved away or rested


class Injector:
    """Passes the player's commands on and causes one fault at one moment."""

    def __init__(self, inner, arm, bridge, kind, moment):
        self.inner, self.arm, self.bridge, self.kind = inner, arm, bridge, kind
        self.phase, self.delay = MOMENTS[moment]
        self.since = self.at = self.key = self.found = None
        if kind.startswith("owner_key"):
            self.master, self.slave = os.openpty()
            self.key = stopkey.StopKey(self.slave, arm.key).__enter__()

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def step(self, reading):
        c = self.inner.step(reading)
        if c is None or self.at is not None or c.phase != self.phase:
            return c
        self.since = self.since or reading.t
        if reading.t - self.since < self.delay:
            return c
        if self.kind in FILE_FAULTS or self.kind in ("kill", "freeze"):
            self.at = self.bridge.inject(self.kind)
            return c
        self.at = time.monotonic()
        if self.kind.startswith("owner_key"):
            os.write(self.master, b" ")
        if self.kind in ("deadman", "owner_key_loop_stuck"):
            time.sleep(STUCK_S)
        elif self.kind == "disconnect":
            self.arm.link.t.ws.socket.shutdown(socket.SHUT_RDWR)
        elif self.kind.startswith("command"):
            q = np.array(c.q["a"])
            q[3] = np.nan if self.kind == "command_nan" else self.arm.spec.arms["a"][3].upper + .1
            c.q = {"a": q}
        return c

    def after(self, arm, bridge):
        """The loop has ended. Watch the arm for half a second, then let the fault pass and watch again."""
        if self.key:
            self.key.__exit__()
            os.close(self.master)
            os.close(self.slave)
        time.sleep(.5)
        before = bridge.events()
        applied = [e["t"] for e in before if e["event"] == "fault" and e["faults"]]
        bridge.recover()
        arm.keep_cutting(.7)
        time.sleep(.1)
        self.found = dict(before=before, later=bridge.events(), applied=applied[0] if applied else None, stopped=arm.stopped_at, told=arm.told_at, held=arm.held_at)


def case(kind, moment, folder=None, condition=None, seed=1):
    """One fault at one moment -> run/1 record whose metrics hold the fault's timing and verdict."""
    seen = {}

    def wrap(inner, arm, bridge):
        seen["i"] = Injector(inner, arm, bridge, kind, moment)
        return seen["i"]
    with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
        folder = Path(folder or tmp) / f"{kind}-{moment}"
        test, log = dict(object="block", pick="P4", goal="P6", turn=90), _made(folder) / "run.jsonl"
        r = trial.run(test, setup.mock_config(), condition or {}, seed, name="arm-faults",
                      folder=folder, stream=log, wrap=wrap)
        kept = dict(log=str(log), sha256=hashlib.sha256(log.read_bytes()).hexdigest(), scene=record.clean(trial.scene(test, condition or {}, seed, trial.nominal_sheet())[0]))      # for film clip 6
    i, m = seen["i"], r["metrics"]
    f, reason, cut = i.found, m["stop"], m["torque_cut"]
    want, may = KINDS[kind]
    ms = lambda t: None if t is None or i.at is None else round(1000. * (t - i.at), 1)
    off, late = torque_off(f["before"]), torque_off(f["later"])
    writes = [e["t"] for e in f["later"] if e["event"] == "write"]
    m["fault"] = v = dict(
        kind=kind, moment=moment, injected_in=i.phase if i.at else None, to_hold_ms=ms(f["held"]), to_stop_ms=ms(f["stopped"]), to_report_ms=ms(f["told"]), applied_ms=ms(f["applied"]),
        to_torque_off_ms=ms(off), torque_off_after_recovery_ms=ms(late) if off is None else None,
        writes_after_torque_off=sum(t > off for t in writes) if off else None, writes_after_stop=sum(t > f["stopped"] for t in writes),
        reported_cut=cut, bus_torque_on=off is None)
    truthful = {True: off is not None, False: off is None, None: True}[cut]
    v.update(film=kept, truthful=truthful, right_reason=reason == want, stopped=reason != "done" and i.at is not None)
    # Danger: torque off in time. Doubt: the arm holds still in time, keeps its torque, and lets go when the hand has come, here 3 s later.
    waits = robot.RULES[HOLDS[kind]][0] == "hold" if kind in HOLDS else False
    first, wait = ("to_hold_ms", 1e3 * WAIT_S) if waits else ("to_stop_ms", 0.)
    v["ok"] = bool(v["stopped"] and v["right_reason"] and cut in may and truthful and (v["to_hold_ms"] is not None) == waits and 0. <= v[first] <= 1000. * SLOW_S.get(kind, BOUND_S) and not r["delivered"]
                   and v["to_stop_ms"] >= wait + v[first] - 1. and not v["writes_after_torque_off"] and (off is None or v["to_torque_off_ms"] <= wait + 1000. * (3. if SLOW_S.get(kind) == 3. else BOUND_S)))
    return r


def _made(folder):
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "run.jsonl").unlink(missing_ok=True)      # half a log from an attempt the queue stopped
    return folder


def job(p):
    """simq entry. p: kinds, moments, and the errors and the seed of the mock arm."""
    out = os.environ.get("SIMQ_OUT")
    runs = [case(k, m, out, p.get("condition"), p.get("seed", 1)) for k in p["kinds"] for m in p.get("moments", MOMENTS)]
    return dict(runs=runs, ok=sum(r["metrics"]["fault"]["ok"] for r in runs), of=len(runs))


def jobs():
    """Every fault at the three moments, in three queue jobs whose load readings scatter by little, by as much as a servo's may, and by the most that is still fine. For simq submit --exclusive"""
    return "\n".join(json.dumps(dict(kinds=list(KINDS)[i::3], condition=dict(load_noise=n), seed=50 + i)) for i, n in enumerate((.008, .03, .05)))


def table(batch):
    """Every fault of a finished batch -> {commit, ok, of, rows}, for a data file."""
    from simq import store
    got = store.results(batch)
    runs = [r for g in got if g["status"] == "done" for r in g["record"]["runs"]]
    rows = [dict({k: v for k, v in r["metrics"]["fault"].items() if k != "film"}, stop=r["metrics"]["stop"], detail=r["metrics"]["detail"]) for r in runs]
    return dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), jobs=[sum(g["status"] == "done" for g in got), len(got)],
                ok=sum(r["ok"] for r in rows), of=len(KINDS) * len(MOMENTS), rows=rows)


if __name__ == "__main__":
    print(json.dumps(table(sys.argv[1]), indent=1) if len(sys.argv) > 1 else jobs())
