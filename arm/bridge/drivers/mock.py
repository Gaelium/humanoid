"""In-memory servo simulation for hardware-free development (``--mock``).

Each servo eases toward its goal on every read, so position readback looks
alive. Crucially for testing the safety layer, temperature *rises* while
torque is on in proportion to load (how far the servo is from its goal) and
cools toward ambient when torque is off — so a far goal held under torque
heats up and trips the bridge's thermal watchdog, just like a stalled real
servo would. Telemetry uses the normalized units of ``drivers.base``.

Fault injection (safety testing; off unless asked for):

* ``inject_fault("thermal" | "overload", ids)`` makes those servos read over
  temperature or at full load until ``clear_faults()``, so the bridge's
  watchdogs trip on demand instead of after minutes of simulated heating.
* ``inject_fault("buserror")`` makes every bus call raise ``OSError`` until
  ``clear_faults()`` (ids are ignored: the whole bus fails), as when an arm's
  USB cable is pulled or its adapter dies: nothing reaches the servos, so
  nothing can cut their torque either (a real servo holds its last goal).
  Only ``close`` still succeeds.
* ``inject_fault("hang")`` makes every bus call block until the fault is
  cleared (``clear_faults()`` or the fault file), as when a USB adapter
  wedges and a read never returns: the bridge holds its bus lock in that
  call, so it answers no request that needs the bus, and its safety monitor
  (which reads the bus) stops too. Its WebSocket stays open. A released call
  then completes normally. Only ``close`` does not block.
* ``fault_file``: a JSON file the mock re-reads whenever it changes (at the
  start of every bus call), e.g. ``{"thermal": [3]}``, ``{"overload": "all"}``,
  ``{"buserror": true}`` or ``{"hang": true}`` (``{}`` clears). This is how
  a test injects a fault into a bridge running in another process
  (``python -m bridge --mock --mock-fault-file PATH``).
* ``event_log``: appends one JSON line per bus event (open, close, torque
  on/off, target write, fault applied, bus call failed by ``buserror``,
  bus call blocked by ``hang`` and released)
  stamped with ``time.monotonic()``, which every process on the machine
  shares, so torque-off latencies can be measured across two bridge
  processes.
"""

from __future__ import annotations

import json
import os
import time
from collections.abc import Iterable
from dataclasses import dataclass, field

from .base import DriverSpec, SafetyDefaults, ServoGains, ServoInfo, ServoReading

# STS-like 12-bit encoder midpoint — the mock's resting position.
_MIDPOINT = 2048

_AMBIENT_TEMP = 30.0

_MOCK_SAFETY = SafetyDefaults()

# What an injected fault reads: well past the default thresholds (65 °C, 0.9).
_FAULT_TEMP_C = 90
_FAULT_LOAD = 1.0

# Fault kinds the mock can inject. "buserror" fails the whole bus and "hang"
# blocks it (see the module doc).
FAULT_KINDS: tuple[str, ...] = ("thermal", "overload", "buserror", "hang")

# How often a call blocked by "hang" looks for the fault to be cleared (s).
_HANG_POLL_S = 0.01


@dataclass
class MockBus:
    _goal: dict[int, int] = field(default_factory=dict)
    _pos: dict[int, float] = field(default_factory=dict)
    _temp: dict[int, float] = field(default_factory=dict)
    _gains: dict[int, tuple[int, int, int]] = field(default_factory=dict)
    _ids: list[int] = field(default_factory=list)
    _torque: bool = False
    # Fault injection (see the module doc). None = every servo on the bus.
    fault_file: str | None = None
    event_log: str | None = None
    _faults: dict[str, frozenset[int] | None] = field(default_factory=dict)
    _fault_file_mtime: int | None = None

    def spec(self) -> DriverSpec:
        return DriverSpec(name="mock", safety=_MOCK_SAFETY)

    def open(self, port: str, baud: int, ids: list[int]) -> list[ServoInfo]:
        self._bus_call("open")
        self._ids = list(ids)
        for sid in ids:
            self._goal.setdefault(sid, _MIDPOINT)
            self._pos.setdefault(sid, float(_MIDPOINT))
            self._temp.setdefault(sid, _AMBIENT_TEMP)
        self._log("open", ids=list(ids))
        return [ServoInfo(id=sid, model="MOCK") for sid in ids]

    def close(self) -> None:
        self._torque = False
        self._log("close")

    # -- fault injection ------------------------------------------------------

    def inject_fault(self, kind: str, ids: Iterable[int] | None = None) -> None:
        """Make servos read faulty until ``clear_faults``.

        :param kind: ``"thermal"`` (reads 90 °C), ``"overload"`` (reads load
            1.0), ``"buserror"`` (every bus call but ``close`` raises) or
            ``"hang"`` (every bus call but ``close`` blocks until cleared)
        :param ids: affected servo ids; None = every servo on the bus
            (ignored for ``"buserror"`` and ``"hang"``)
        :raises ValueError: for an unknown kind
        """
        if kind not in FAULT_KINDS:
            raise ValueError(f"unknown mock fault {kind!r} (known: {', '.join(FAULT_KINDS)})")
        self._faults[kind] = None if ids is None else frozenset(int(i) for i in ids)
        self._log("fault", faults=self._faults_json())

    def clear_faults(self) -> None:
        """Remove every injected fault."""
        self._faults = {}
        self._log("fault", faults={})

    def _faulted(self, kind: str, sid: int) -> bool:
        if kind not in self._faults:
            return False
        ids = self._faults[kind]
        return ids is None or sid in ids

    def _bus_call(self, op: str) -> None:
        """Start of every bus call: apply a changed fault file, block the call
        while ``hang`` is injected, then fail it while ``buserror`` is.

        :raises OSError: while the bus is failed
        """
        self._poll_fault_file()
        if "hang" in self._faults:
            self._log("bus_hang", op=op)
            # Blocks this call (the bridge's bus thread) until the fault is
            # cleared, in this process or through the fault file.
            while "hang" in self._faults:
                time.sleep(_HANG_POLL_S)
                self._poll_fault_file()
            self._log("bus_hang_released", op=op)
        if "buserror" in self._faults:
            self._log("bus_error", op=op)
            raise OSError(f"mock bus error: {op} failed (no answer from the servo bus; injected buserror)")

    def _faults_json(self) -> dict[str, object]:
        return {k: ("all" if v is None else sorted(v)) for k, v in self._faults.items()}

    def _poll_fault_file(self) -> None:
        """Apply ``fault_file`` when it changed since the last look."""
        if self.fault_file is None:
            return
        try:
            mtime = os.stat(self.fault_file).st_mtime_ns
        except OSError:
            return
        if mtime == self._fault_file_mtime:
            return
        try:
            with open(self.fault_file, encoding="utf-8") as fh:
                spec = json.load(fh)
        except (OSError, ValueError):
            return  # half-written or bad file: keep the current faults, look again next time
        self._fault_file_mtime = mtime
        faults: dict[str, frozenset[int] | None] = {}
        if isinstance(spec, dict):
            for kind in FAULT_KINDS:
                value = spec.get(kind)
                if value is None or value is False:
                    continue
                if value is True or value == "all":
                    faults[kind] = None
                elif isinstance(value, list):
                    try:
                        faults[kind] = frozenset(int(i) for i in value)
                    except (TypeError, ValueError):
                        # A servo id that is not a number: keep the current
                        # faults (never fail the bus call); applied once fixed.
                        self._log("fault_file_error", kind=kind)
                        return
        self._faults = faults
        self._log("fault", faults=self._faults_json())

    def _log(self, event: str, **fields: object) -> None:
        if self.event_log is None:
            return
        line = json.dumps({"t": time.monotonic(), "event": event, **fields})
        with open(self.event_log, "a", encoding="utf-8") as fh:
            fh.write(line + "\n")

    def ping(self, ids: list[int]) -> list[ServoInfo]:
        self._bus_call("ping")
        return [ServoInfo(id=sid, model="MOCK") for sid in (ids or self._ids)]

    def read_positions(self, ids: list[int]) -> list[ServoReading]:
        self._bus_call("read_positions")
        out: list[ServoReading] = []
        for sid in (ids or self._ids):
            goal = self._goal.get(sid, _MIDPOINT)
            cur = self._pos.get(sid, float(_MIDPOINT))
            # Load fraction ~ distance to goal (a stalled/straining servo reads high).
            load = min(1.0, abs(goal - cur) / 2000.0)
            cur += (goal - cur) * 0.4  # ease toward goal
            self._pos[sid] = cur
            temp = self._temp.get(sid, _AMBIENT_TEMP)
            if self._torque:
                temp += load * 5.0  # heat under load while energized
            else:
                temp += (_AMBIENT_TEMP - temp) * 0.2  # cool toward ambient
            self._temp[sid] = temp
            temperature = int(round(temp))
            if self._faulted("thermal", sid):
                temperature = max(temperature, _FAULT_TEMP_C)
            if self._faulted("overload", sid):
                load = _FAULT_LOAD
            out.append(
                ServoReading(
                    id=sid,
                    ticks=int(round(cur)),
                    load=load,
                    temperature=temperature,
                    voltage=12.0,
                )
            )
        return out

    def write_positions(self, targets: dict[int, int]) -> None:
        self._bus_call("write_positions")
        for sid, ticks in targets.items():
            self._goal[sid] = int(ticks)
        self._log("write", n=len(targets))

    def set_torque(self, enable: bool, ids: list[int]) -> None:
        self._bus_call("set_torque")
        self._torque = enable
        self._log("torque", on=bool(enable))

    def set_torque_limit(self, fraction: float, ids: list[int]) -> None:
        self._bus_call("set_torque_limit")
        # No mechanical effect in the mock; accepted for protocol parity.
        _ = (fraction, ids)

    def set_acceleration(self, value: int, ids: list[int]) -> None:
        self._bus_call("set_acceleration")
        _ = (value, ids)

    def read_homing_offsets(self, ids: list[int]) -> dict[int, int]:
        self._bus_call("read_homing_offsets")
        # Stable zeros so the drift check never false-positives in mock.
        return {sid: 0 for sid in (ids or self._ids)}

    def read_gains(self, ids: list[int]) -> dict[int, tuple[int, int, int]]:
        self._bus_call("read_gains")
        # Feetech factory defaults until written.
        return {sid: self._gains.get(sid, (32, 32, 0)) for sid in (ids or self._ids)}

    def read_loop(self, ids: list[int]) -> dict[int, tuple[float, ...]]:
        """The three gains and both dead zones: 1 tick each from the factory."""
        return {sid: (*g, 1, 1) for sid, g in self.read_gains(ids).items()}

    def write_gains(self, gains: dict[int, ServoGains]) -> None:
        self._bus_call("write_gains")
        for sid, g in gains.items():
            cur = self._gains.get(sid, (32, 32, 0))
            self._gains[sid] = (
                cur[0] if g.p is None else g.p,
                cur[1] if g.d is None else g.d,
                cur[2] if g.i is None else g.i,
            )

    def set_goal_speed(self, value: int, ids: list[int]) -> None:
        self._bus_call("set_goal_speed")
        _ = (value, ids)
