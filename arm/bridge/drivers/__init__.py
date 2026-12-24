"""Driver registry: bus-protocol name → ``ServoBus`` factory.

Changed in this copy (arm/sources.json): every driver but the mock asks arm/setup.py before it opens a port, so this
copy drives a real arm only as ``arm.bridge``, started by ``python -m arm.run bridge``.

The browser names a protocol in its ``connect`` request (from the robot
profile's ``busProtocol``); the server instantiates the matching driver here.

Adding a vendor driver:
  1. Implement the ``ServoBus`` protocol (see ``base.py``) in a new module,
     normalizing telemetry units at the driver boundary and publishing a
     ``spec()`` with safety defaults for the hardware family.
  2. ``register("your-protocol", YourBus)`` below.
  3. Add the protocol name to ``BusProtocol`` / the servo presets in the
     browser (``src/types/robotProfile.ts``, ``src/realrobot/servoPresets.ts``)
     so the profile editor offers it.
"""

from __future__ import annotations

from collections.abc import Callable

from .base import (
    DriverSpec,
    SafetyDefaults,
    ServoBus,
    ServoGains,
    ServoInfo,
    ServoReading,
    Unconfirmed,
    merge_gains,
)
from .feetech import FeetechBus, allowed
from .mock import MockBus

__all__ = [
    "DriverSpec",
    "SafetyDefaults",
    "ServoBus",
    "ServoGains",
    "ServoInfo",
    "ServoReading",
    "Unconfirmed",
    "available",
    "create",
    "merge_gains",
    "register",
]

_REGISTRY: dict[str, Callable[[], ServoBus]] = {}


def register(name: str, factory: Callable[[], ServoBus]) -> None:
    """Register a driver factory under a bus-protocol name."""
    _REGISTRY[name] = factory


def create(name: str) -> ServoBus:
    """Instantiate the driver for a protocol name.

    :raises ValueError: for an unknown protocol (lists the known ones).
    :raises PermissionError: for any driver but the mock, unless the owner started it (``allowed``).
    """
    if name != "mock":
        allowed(name)
    factory = _REGISTRY.get(name)
    if factory is None:
        known = ", ".join(sorted(_REGISTRY))
        raise ValueError(f"unknown bus protocol {name!r} (available: {known})")
    return factory()


def available() -> list[str]:
    """Names of all registered drivers."""
    return sorted(_REGISTRY)


register("mock", MockBus)
register("feetech-sts", lambda: FeetechBus(protocol_end=0, name="feetech-sts"))
# Same control table over the SCS wire variant — UNTESTED on real SCS hardware.
register("feetech-scs", lambda: FeetechBus(protocol_end=1, name="feetech-scs"))
