"""Every fault must stop the loop: one injected fault per try, before the grasp, while carrying, before the release.

    python -m simq smoke --entry arm.faults:job --params '{"kinds": ["hang"], "moments": ["carrying"]}'
    python -m arm.faults > FILE; python -m simq submit --track pkg4 --exclusive --batch NAME --entry arm.faults:job --jobs FILE
    python -m arm.faults NAME > arm/results/faults.json         after the batch

The mock arm runs behind the real bridge code in its own process, on the wall clock. Times are measured on the
machine's monotonic clock, which both processes share: from the injection to the loop's stop, and to the bus
event "torque off". What the loop reported about torque is compared with what the bus did:

    report True     the bridge confirmed torque off, and the bus log must agree
    report False    the bridge said the bus call failed, and the bus log must still show torque on
    report None     nobody could know, and the owner was told to cut the power
"""
import json
import os
from pathlib import Path
import socket
import sys
import tempfile
import time

import numpy as np

from . import setup, stopkey, trial
from .mockbridge import FILE_FAULTS, torque_off

# fault -> (stop reason expected, what the loop may truthfully say about torque)
KINDS = {
    "thermal": ("overtemp", (True,)), "overload": ("overload", (True,)), "mute": ("lost_messages", (True,)), "deaf": ("overload", (True,)),
    "readback": ("joint_limit", (True,)), "command_limit": ("joint_limit", (True,)), "command_nan": ("joint_limit", (True,)),
    "deadman": ("deadman", (True,)), "owner_key": ("owner_key", (True,)), "owner_key_loop_stuck": ("owner_key", (True,)),
    "buserror": ("bus_error", (False,)), "hang": ("bus_hang", (None,)), "freeze": ("bus_hang", (None,)),
    "kill": ("disconnect", (None,)), "disconnect": ("disconnect", (None,)),
}
MOMENTS = {"before_grasp": ("reach", .2), "carrying": ("carry", .4), "before_release": ("lower", .4)}
BOUND_S = .7                # bimanual-fold's bound for a fault to torque off its arms (real/loop/bridges.py)
STUCK_S = .9
SLOW_S = dict(deadman=BOUND_S + STUCK_S, owner_key_loop_stuck=BOUND_S + STUCK_S, deaf=3.)     # to the loop's stop: a stuck loop
                            # cannot report before it wakes; a deaf servo shows only once its goal has moved away or rested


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
        self.found = dict(before=before, later=bridge.events(), applied=applied[0] if applied else None, stopped=arm.stopped_at, told=arm.told_at)


def case(kind, moment, side="left", jaw="parallel48", folder=None):
    """One fault at one moment -> run/1 record whose metrics hold the fault's timing and verdict."""
    seen = {}

    def wrap(inner, arm, bridge):
        seen["i"] = Injector(inner, arm, bridge, kind, moment)
        return seen["i"]
    with tempfile.TemporaryDirectory(prefix="arm-") as tmp:
        folder = Path(folder or tmp) / f"{kind}-{moment}"
        r = trial.run(dict(object="block", pick="P4", goal="P6", turn=90), setup.mock_config(side, jaw), {}, 1, name="arm-faults",
                      folder=folder, stream=None if folder is None else _made(folder) / "run.jsonl", wrap=wrap)
    i, m = seen["i"], r["metrics"]
    f, reason, cut = i.found, m["stop"], m["torque_cut"]
    want, may = KINDS[kind]
    ms = lambda t: None if t is None or i.at is None else round(1000. * (t - i.at), 1)
    off, late = torque_off(f["before"]), torque_off(f["later"])
    writes = [e["t"] for e in f["later"] if e["event"] == "write"]
    m["fault"] = v = dict(
        kind=kind, moment=moment, injected_in=i.phase if i.at else None, to_stop_ms=ms(f["stopped"]), to_report_ms=ms(f["told"]), applied_ms=ms(f["applied"]),
        to_torque_off_ms=ms(off), torque_off_after_recovery_ms=ms(late) if off is None else None,
        writes_after_torque_off=sum(t > off for t in writes) if off else None, writes_after_stop=sum(t > f["stopped"] for t in writes),
        reported_cut=cut, bus_torque_on=off is None)
    truthful = {True: off is not None, False: off is None, None: True}[cut]
    v.update(truthful=truthful, right_reason=reason == want, stopped=reason != "done" and i.at is not None)
    v["ok"] = bool(v["stopped"] and v["right_reason"] and cut in may and truthful and 0. <= v["to_stop_ms"] <= 1000. * SLOW_S.get(kind, BOUND_S) and not r["delivered"]
                   and not v["writes_after_torque_off"] and (off is None or v["to_torque_off_ms"] <= 1000. * (SLOW_S["deaf"] if kind == "deaf" else BOUND_S)))
    return r


def _made(folder):
    folder.mkdir(parents=True, exist_ok=True)
    return folder


def job(p):
    """simq entry. p: kinds, moments, and optionally side and jaw."""
    out = os.environ.get("SIMQ_OUT")
    runs = [case(k, m, p.get("side", "left"), p.get("jaw", "parallel48"), out) for k in p["kinds"] for m in p.get("moments", MOMENTS)]
    return dict(runs=runs, ok=sum(r["metrics"]["fault"]["ok"] for r in runs), of=len(runs))


def jobs(**more):
    """One queue job per fault, each at the three moments."""
    return "\n".join(json.dumps(dict(kinds=[k], **more)) for k in KINDS) + "\n"


def table(batch):
    """Every fault of a finished batch -> {commit, ok, of, rows}, for a data file."""
    from simq import store
    got = store.results(batch)
    runs = [r for g in got if g["status"] == "done" for r in g["record"]["runs"]]
    rows = [dict(r["metrics"]["fault"], stop=r["metrics"]["stop"], detail=r["metrics"]["detail"]) for r in runs]
    return dict(batch=batch, source="mock", simulated=True, commit=sorted({g["commit"] for g in got}), jobs=[sum(g["status"] == "done" for g in got), len(got)],
                ok=sum(r["ok"] for r in rows), of=len(KINDS) * len(MOMENTS), rows=rows)


if __name__ == "__main__":
    print(json.dumps(table(sys.argv[1]), indent=1) if len(sys.argv) > 1 else jobs().strip())
