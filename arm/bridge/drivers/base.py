"""Shared driver contract for the robot-sim bridge.

Changed in this copy (arm/sources.json): readings also carry the registers a servo forgets when it restarts, and
writes that matter for safety are confirmed or raise ``Unconfirmed``.

A *driver* owns one servo-bus protocol (Feetech STS, mock, a future vendor…)
and hides every vendor-specific register/unit behind the ``ServoBus`` protocol
below. Everything the server and browser see is NORMALIZED:

* ``temperature`` — integer °C
* ``voltage`` — float volts (e.g. ``12.1``)
* ``load`` — float fraction of full-scale torque, signed, ``-1.0..1.0``
* torque limit — fraction ``0.0..1.0`` of the servo's maximum

Deliberately NOT normalized (driver-native passthroughs, documented per
driver): ``acceleration``, ``goal_speed``, and the P/D/I ``gains`` — these are
raw register semantics with no portable meaning across vendors.

Each driver also publishes a ``DriverSpec`` with safe default safety
thresholds for its hardware family; the server uses them when the operator
doesn't override via CLI flags.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Protocol


@dataclass
class ServoReading:
    """A single servo's reported state (normalized units — see module doc)."""

    id: int
    ticks: int
    load: float | None = None
    temperature: int | None = None
    voltage: float | None = None
    # What a servo forgets when it restarts, read back with every reading. None = this driver does not say.
    torque: bool | None = None
    limit: float | None = None  # torque limit, fraction
    acceleration: int | None = None
    speed: int | None = None  # goal speed cap, ticks/s

    def to_json(self) -> dict[str, object]:
        out: dict[str, object] = {"id": self.id, "ticks": self.ticks}
        for name in ("torque", "limit", "acceleration", "speed"):
            if getattr(self, name) is not None:
                out[name] = getattr(self, name)
        if self.load is not None:
            out["load"] = round(self.load, 4)
        if self.temperature is not None:
            out["temperature"] = self.temperature
        if self.voltage is not None:
            out["voltage"] = round(self.voltage, 2)
        return out


@dataclass
class ServoInfo:
    id: int
    model: str | None = None

    def to_json(self) -> dict[str, object]:
        out: dict[str, object] = {"id": self.id}
        if self.model is not None:
            out["model"] = self.model
        return out


@dataclass
class ServoGains:
    """Position-loop gain registers for one servo (driver-native values).

    ``None`` = leave unchanged. On Feetech these are EEPROM registers — written
    values persist across power cycles (the bridge logs prior values so they
    can be restored). Feetech factory defaults are P=32, D=32, I=0.
    """

    p: int | None = None
    d: int | None = None
    i: int | None = None

    def is_empty(self) -> bool:
        return self.p is None and self.d is None and self.i is None


def merge_gains(base: ServoGains | None, override: ServoGains | None) -> ServoGains | None:
    """Field-level merge: override wins where set, else base, else unchanged."""
    if base is None:
        return override
    if override is None:
        return base
    return ServoGains(
        p=override.p if override.p is not None else base.p,
        d=override.d if override.d is not None else base.d,
        i=override.i if override.i is not None else base.i,
    )


@dataclass(frozen=True)
class SafetyDefaults:
    """Per-hardware-family safety thresholds a driver ships as defaults."""

    max_temp_c: int = 65
    max_load_frac: float = 0.9
    torque_limit_frac: float = 0.6
    acceleration: int = 50
    min_voltage_v: float = 9.5


@dataclass(frozen=True)
class DriverSpec:
    """Driver identity + its safety defaults."""

    name: str
    safety: SafetyDefaults = field(default_factory=SafetyDefaults)


class Unconfirmed(OSError):
    """A servo did not confirm what was written to it. After a torque-off nobody knows then whether the arm is limp."""


class ServoBus(Protocol):
    """The bus operations the WebSocket server needs (normalized units).

    ``set_torque``, ``set_torque_limit``, ``set_acceleration`` and ``set_goal_speed`` return only when every servo has
    confirmed the new value, and raise ``Unconfirmed`` naming the others."""

    def spec(self) -> DriverSpec: ...
    def open(self, port: str, baud: int, ids: list[int]) -> list[ServoInfo]: ...
    def close(self) -> None: ...
    def ping(self, ids: list[int]) -> list[ServoInfo]: ...
    def read_positions(self, ids: list[int]) -> list[ServoReading]: ...
    def write_positions(self, targets: dict[int, int]) -> None: ...
    def set_torque(self, enable: bool, ids: list[int]) -> None: ...
    def set_torque_limit(self, fraction: float, ids: list[int]) -> None: ...
    def set_acceleration(self, value: int, ids: list[int]) -> None: ...
    def read_homing_offsets(self, ids: list[int]) -> dict[int, int]: ...
    def read_gains(self, ids: list[int]) -> dict[int, tuple[int, int, int]]: ...
    def read_loop(self, ids: list[int]) -> dict[int, tuple[float, ...]]: ...  # P, D, I and the two dead zones in ticks
    def write_gains(self, gains: dict[int, ServoGains]) -> None: ...
    def set_goal_speed(self, value: int, ids: list[int]) -> None: ...
