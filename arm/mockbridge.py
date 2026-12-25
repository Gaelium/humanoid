"""The arm's bridge, the same code and limits as for the real arm, in its own process with arm/simbus.py on the bus.

    python -m arm.mockbridge SPEC.json      child process: listens on a free port of 127.0.0.1
    MockBridge(folder, spec)                starts it, injects faults into it, reads its event log

Fault injection and event reading follow bimanual-fold real/loop/bridges.py (485dcd9), for one arm. The child
leaves when its parent is gone, so an aborted job leaves nothing running.
"""
import asyncio
import contextlib
import json
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import time

from . import link

FILE_FAULTS = {"thermal": {"thermal": [3]}, "overload": {"overload": [2]}, "buserror": {"buserror": True}, "hang": {"hang": True},
               "mute": {"mute": [3]}, "deaf": {"deaf": True}, "readback": {"readback": {"5": 1500}}, "stuck": {"stuck": [1, 2, 3, 4]}, "volts": {"volts": 7.},
               "restart": {"restart": [2]}, "encoder": {"stuck": [2]}, "loads_dead": {"unloaded": True}, "cold": {"cold": [3]}, "overload_every_third": {"overload": [2], "every": 3}}


def limits():
    """What the bridge of a real arm is started with, as arguments of its server."""
    b = link.BRIDGE
    return dict(watchdog_ms=b["watchdogMs"], max_load=b["maxLoad"], torque_limit=b["limit"], goal_speed=b["speed"], acceleration=b["acceleration"], min_voltage=b["minVoltage"])


class MockBridge:
    def __init__(self, folder, spec):
        self.dir = Path(folder)
        self.dir.mkdir(parents=True, exist_ok=True)
        self.token = secrets.token_hex(16)
        self.faults, self.log, self.truth = (self.dir / n for n in ("faults.json", "events.jsonl", "truth.jsonl"))
        (self.dir / "spec.json").write_text(json.dumps(spec))
        env = dict(os.environ, ARM_MOCK_TOKEN=self.token)
        with open(self.dir / "bridge.txt", "w") as out:
            self.p = subprocess.Popen([sys.executable, "-m", "arm.mockbridge", str(self.dir.resolve())], env=env, stdout=out,
                                      stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, cwd=Path(__file__).resolve().parent.parent)
        end = time.monotonic() + 30.
        while not (self.dir / "port").exists():
            if self.p.poll() is not None or time.monotonic() > end:
                self.stop()
                raise RuntimeError("mock bridge did not start: " + (self.dir / "bridge.txt").read_text()[-800:])
            time.sleep(.02)
        self.url = f"ws://127.0.0.1:{int((self.dir / 'port').read_text())}"

    def set_faults(self, faults):
        tmp = self.faults.with_suffix(".tmp")
        tmp.write_text(json.dumps(faults))
        os.replace(tmp, self.faults)

    def inject(self, kind):
        """Returns the time of injection on the clock the event log uses."""
        t = time.monotonic()
        if kind in FILE_FAULTS:
            self.set_faults(FILE_FAULTS[kind])
        else:
            self.p.send_signal(dict(kill=signal.SIGKILL, freeze=signal.SIGSTOP)[kind])
        return t

    def recover(self):
        """What a real cable or adapter might do after the stop: work again."""
        if self.p.poll() is None:
            self.p.send_signal(signal.SIGCONT)
            self.set_faults({})

    def events(self):
        return rows(self.log)

    def stop(self):
        if self.p.poll() is None:
            self.recover()
            self.p.terminate()
            try:
                self.p.wait(3.)
            except subprocess.TimeoutExpired:
                self.p.kill()
                self.p.wait()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.stop()


def rows(path):
    out = []
    if Path(path).exists():
        for line in Path(path).read_text().splitlines():
            with contextlib.suppress(json.JSONDecodeError):         # the last line may be half written
                out.append(json.loads(line))
    return out


def torque_off(events):
    """When torque last went off after it was last on, or None while it is on."""
    on = [i for i, e in enumerate(events) if e["event"] == "torque" and e["on"]]
    off = [e["t"] for e in events[on[-1] + 1:] if e["event"] == "torque" and not e["on"] or e["event"] == "close"] if on else []
    return off[0] if off else None


class _Quiet:
    """Console of the child without the pairing code."""

    def __init__(self, f):
        self.f = f

    def write(self, s):
        return self.f.write("[bridge] pairing code: (not logged)" if "pairing code:" in s else s)

    def flush(self):
        self.f.flush()


def bus(spec, **files):
    """The simulated arm on the bus. SimBus keeps the motor forces of its first instant, worked out before its torque went off, until its first
    step of 2 ms. On the wall clock two readings fit in there: they showed 0.62 of full load on a limp arm, and the loop refused to switch torque on
    (45 of 54 cases of pkg4-fault15)."""
    import mujoco
    from . import simbus
    b = simbus.bus_from(spec, **files)
    mujoco.mj_forward(b.m, b.d)
    return b


LIES = (-.9, -.7, .2, -.3, .4, .5)          # rad from the start pose: where the arm is before the made-up owner takes it, its hand well above the table


def carried(b, after=1., seconds=4.):
    """Before the torque comes on for the first time, somebody brings the limp arm from LIES to where it stands now: every joint at the same pace, after a moment. (arm/run.py gives no torque to an arm that nobody has moved.)"""
    import mujoco
    import numpy as np
    there, advance, began = b.d.qpos[b.qa].copy(), b.advance, b.clock()
    low, high = b.m.jnt_range[b.m.dof_jntid[b.dof]].T
    b.d.qpos[b.qa] = np.clip(there + [*LIES, 0.], np.minimum(low, there), np.maximum(high, there))
    off = b.d.qpos[b.qa] - there
    b.d.qvel[:] = 0.
    mujoco.mj_forward(b.m, b.d)

    def on():
        nonlocal off
        if b.on:
            off = None
        if off is not None:
            b.held_at = there + off * (1. - np.clip((b.clock() - began - after) / seconds, 0., 1.))
        advance()
    b.advance = on
    b.power(b.on)
    return b


async def serve(folder):
    from .bridge import drivers
    from .bridge.server import BridgeServer
    spec = json.loads((folder / "spec.json").read_text())
    moved = carried if spec.pop("lies", False) else lambda b: b
    drivers.register("mock", lambda: moved(bus(spec, fault_file=str(folder / "faults.json"), event_log=str(folder / "events.jsonl"), truth=str(folder / "truth.jsonl"))))
    server = BridgeServer(mock=True, pairing_token=os.environ.pop("ARM_MOCK_TOKEN"), **limits())
    parent = os.getppid()
    async with server.listen("127.0.0.1", 0) as ws:
        (folder / "port.tmp").write_text(str(ws.sockets[0].getsockname()[1]))
        os.replace(folder / "port.tmp", folder / "port")
        stopped = asyncio.ensure_future(server.until_stopped())
        while os.getppid() == parent and not stopped.done():
            await asyncio.sleep(.5)


if __name__ == "__main__":
    with contextlib.redirect_stdout(_Quiet(sys.stdout)):
        asyncio.run(serve(Path(sys.argv[1])))
