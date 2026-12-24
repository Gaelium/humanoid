"""Entry point: ``python -m bridge`` (or ``robot-sim-bridge``) starts the
real-robot WebSocket bridge.

Examples:
    python -m bridge --mock                 # no hardware, simulated servos
    python -m bridge                        # real bus (driver chosen at connect)
    python -m bridge --ws-port 8765         # custom WebSocket port
    python -m bridge --kd 64 --gain 2:p=16,d=96 --gain 3:p=16,d=96
                                            # servo position-loop gain tuning
    python -m bridge --list-drivers         # show available bus drivers
    python -m bridge --allow-dev-origins    # also accept the app's Vite dev server
    python -m bridge --allow-origin https://my-preview.example
                                            # also accept another browser origin
    python -m bridge --ws-port 8766 --watchdog-ms 450
                                            # the second arm of a two-arm rig
                                            # (one bridge per arm: docs/two-arms.md)
    python -m bridge --mock --mock-fault-file faults.json --mock-event-log events.jsonl
                                            # safety testing: inject servo faults

The bridge prints a pairing code at startup; the app must present it before
any command is accepted. By default the only browser origin allowed to connect
is https://simulo.dev.

UNIT NOTE (bridge v2): ``--max-load`` and ``--torque-limit`` are FRACTIONS of
full scale (0..1) — e.g. ``--torque-limit 0.9`` for what used to be ``900``.
"""

from __future__ import annotations

import argparse
import asyncio
from urllib.parse import urlsplit

from . import drivers
from .drivers import ServoGains
from .drivers.mock import MockBus
from .server import DEFAULT_ALLOWED_ORIGINS, BridgeServer

# The Simulo app's Vite dev server. Off by default: any other project served
# from the same local port would be let through to the pairing step.
DEV_ORIGINS: tuple[str, ...] = ("http://localhost:5173", "http://127.0.0.1:5173")


def parse_origin(text: str) -> str:
    """argparse type for ``--allow-origin``: ``scheme://host[:port]``, nothing else."""
    parts = urlsplit(text.strip())
    if (
        parts.scheme not in ("http", "https")
        or not parts.hostname
        or parts.path not in ("", "/")
        or parts.query
        or parts.fragment
        or parts.username is not None
    ):
        raise argparse.ArgumentTypeError(
            f"expected a browser origin like https://example.com or http://localhost:4173, got {text!r}"
        )
    return f"{parts.scheme}://{parts.netloc.lower()}"


def resolve_origins(*, dev: bool, extra: list[str]) -> list[str]:
    """The Origin allowlist: the app, then the opt-in dev origins, then ``--allow-origin``."""
    origins = list(DEFAULT_ALLOWED_ORIGINS)
    for origin in [*(DEV_ORIGINS if dev else ()), *extra]:
        if origin not in origins:
            origins.append(origin)
    return origins


def _parse_gain_spec(spec: str) -> tuple[int, ServoGains]:
    """Parse a ``--gain`` value like ``2:p=16,d=96`` into (servo id, gains)."""
    sid_part, sep, fields_part = spec.partition(":")
    if not sep:
        raise ValueError(f"expected ID:field=N[,field=N...], got {spec!r}")
    sid = int(sid_part)
    gains = ServoGains()
    for item in fields_part.split(","):
        if not item.strip():
            continue
        key, sep, val = item.partition("=")
        if not sep:
            raise ValueError(f"expected field=N in {spec!r}, got {item!r}")
        key = key.strip().lower()
        if key in ("p", "kp"):
            gains.p = int(val)
        elif key in ("d", "kd"):
            gains.d = int(val)
        elif key in ("i", "ki"):
            gains.i = int(val)
        else:
            raise ValueError(f"unknown gain field {key!r} in {spec!r} (use p/d/i)")
    if gains.is_empty():
        raise ValueError(f"no gain fields in {spec!r}")
    return sid, gains


def _fraction(label: str):
    """argparse type for a 0..1 fraction, with a helpful error for old-style 0-1000 values."""

    def parse(text: str) -> float:
        value = float(text)
        if value > 1.5:
            raise argparse.ArgumentTypeError(
                f"{label} is now a FRACTION of full scale (bridge v2): got {text}. "
                f"Did you mean {value / 1000:g}? (old 0-1000 raw units are no longer accepted)"
            )
        if value < 0:
            raise argparse.ArgumentTypeError(f"{label} must be >= 0")
        return value

    return parse


def main() -> None:
    parser = argparse.ArgumentParser(description="robot-sim real-robot bridge")
    parser.add_argument("--ws-host", default="127.0.0.1", help="WebSocket bind host")
    parser.add_argument("--ws-port", type=int, default=8765, help="WebSocket bind port")
    parser.add_argument(
        "--mock",
        action="store_true",
        help="Simulate servos in memory — no serial hardware required.",
    )
    parser.add_argument("--list-drivers", action="store_true", help="List available bus drivers and exit")
    parser.add_argument(
        "--allow-origin",
        action="append",
        default=[],
        type=parse_origin,
        metavar="ORIGIN",
        help="Also accept browser connections from this origin (repeatable), e.g. a preview or self-hosted copy of the app. Default: only https://simulo.dev.",
    )
    parser.add_argument(
        "--allow-dev-origins",
        action="store_true",
        help="Also accept the app's local dev server: http://localhost:5173 and http://127.0.0.1:5173.",
    )
    parser.add_argument("--max-temp", type=int, default=None, help="Auto-estop at/above this servo temp (°C). Default: the driver's (Feetech: 65 — STS servos run 45-60°C normally; their own shutdown is ~70°C).")
    parser.add_argument("--max-load", type=_fraction("--max-load"), default=None, help="Auto-estop at/above this |load| fraction of full scale (0-1). Default: the driver's (0.9).")
    parser.add_argument("--watchdog-ms", type=int, default=700, help="Dead-man timeout once target streaming starts (ms)")
    parser.add_argument("--torque-limit", type=_fraction("--torque-limit"), default=None, help="Running torque cap fraction (0-1) set on connect. Default: the driver's (0.6).")
    parser.add_argument("--accel", type=int, default=None, help="Servo acceleration cap set on connect (driver-native units; Feetech: 0-254, lower=gentler). Default: the driver's (50).")
    parser.add_argument("--kp", type=int, default=None, help="Position P gain for ALL servos (Feetech reg 21, 0-254; factory 32). EEPROM — persists after power-off.")
    parser.add_argument("--kd", type=int, default=None, help="Position D gain for ALL servos (Feetech reg 22, 0-254; factory 32). Higher = more damping. EEPROM.")
    parser.add_argument("--ki", type=int, default=None, help="Position I gain for ALL servos (Feetech reg 23, 0-254; factory 0). EEPROM.")
    parser.add_argument(
        "--gain",
        action="append",
        default=[],
        metavar="ID:p=N,d=N,i=N",
        help="Per-servo gain override, repeatable; fields omitted fall back to --kp/--kd/--ki then the servo's current value. E.g. --gain 2:p=16,d=96",
    )
    parser.add_argument("--speed", type=int, default=None, help="Goal-speed cap for all servos (Feetech reg 46, ticks/s, RAM; 0 = unlimited). Smooths motion between streamed targets.")
    parser.add_argument("--min-voltage", type=float, default=None, help="Warn (not estop) when a servo reports bus voltage below this (V). Brownout evidence. Default: the driver's (9.5V); 0 disables.")
    parser.add_argument(
        "--mock-fault-file",
        default=None,
        metavar="PATH",
        help='With --mock only: inject servo faults for safety testing. A JSON file the mock re-reads whenever it changes, e.g. {"thermal": [3]}, {"overload": "all"}, {"buserror": true} (every bus call fails, as with a pulled USB cable) or {"hang": true} (every bus call blocks until cleared, as with a wedged adapter); {} clears.',
    )
    parser.add_argument(
        "--mock-event-log",
        default=None,
        metavar="PATH",
        help="With --mock only: append one JSON line per mock bus event (open, torque on/off, target write, fault) stamped with time.monotonic(), for latency measurements across bridge processes.",
    )
    args = parser.parse_args()

    if (args.mock_fault_file or args.mock_event_log) and not args.mock:
        parser.error("--mock-fault-file and --mock-event-log need --mock (they never touch real hardware)")
    if args.mock_fault_file or args.mock_event_log:
        fault_file, event_log = args.mock_fault_file, args.mock_event_log
        drivers.register("mock", lambda: MockBus(fault_file=fault_file, event_log=event_log))

    if args.list_drivers:
        for name in drivers.available():
            print(name)
        return

    gains_default: ServoGains | None = None
    if args.kp is not None or args.kd is not None or args.ki is not None:
        gains_default = ServoGains(p=args.kp, d=args.kd, i=args.ki)
    gain_overrides: dict[int, ServoGains] = {}
    for spec in args.gain:
        try:
            sid, gains = _parse_gain_spec(spec)
        except ValueError as exc:
            parser.error(f"--gain {spec!r}: {exc}")
        gain_overrides[sid] = gains

    server = BridgeServer(
        mock=args.mock,
        max_temp=args.max_temp,
        max_load=args.max_load,
        watchdog_ms=args.watchdog_ms,
        torque_limit=args.torque_limit,
        acceleration=args.accel,
        gains_default=gains_default,
        gain_overrides=gain_overrides,
        goal_speed=args.speed,
        min_voltage=args.min_voltage,
        allowed_origins=resolve_origins(dev=args.allow_dev_origins, extra=args.allow_origin),
    )
    try:
        asyncio.run(server.serve(args.ws_host, args.ws_port))
    except KeyboardInterrupt:
        print("\n[bridge] shutting down")


if __name__ == "__main__":
    main()
