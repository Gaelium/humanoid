"""WebSocket server bridging the browser RealRobotClient to a servo-bus driver.

Changed in this copy (arm/sources.json), for one arm with a person beside it:
  * one paired client at a time, and one ``connect`` per client;
  * a torque-off that the servos did not confirm is repeated for up to 20 s and said on the console;
  * low voltage cuts torque instead of warning, and so does a servo whose torque, torque limit, acceleration or
    speed cap is not what this bridge set (a servo forgets them when it restarts);
  * limits that a servo does not confirm at connect refuse the connection;
  * Ctrl-C, a closed terminal and SIGTERM cut torque before the bridge ends;
  * a bad reading of the monitor is not forgiven at once by a good one, and a computer that slept with torque on is a stop;
  * the reply to ``connect`` says which limits are in force, so that the client can refuse a bridge without them, and how the
    driver reads its servos.

Speaks the JSON protocol in ``src/realrobot/protocol.ts`` — requests carry a
``reqId`` echoed on the matching ``{reqId, ok, ...}`` / ``{reqId, ok:false,
error}`` response. The server also pushes unsolicited ``{event: "safety_estop",
reason}`` frames when a safeguard fires.

Who may connect (a browser lets ANY web page open a WebSocket to loopback):
  * Origin allowlist — a handshake whose ``Origin`` header is not on the list
    is refused with HTTP 403. A client that sends no Origin is not a browser
    and passes this check.
  * Pairing token — generated at startup and printed to the console. The
    first frame on every connection must be ``{op: "auth", token}``. Until it
    matches, nothing reaches the dispatcher, no monitor runs, and closing the
    socket touches no state (so it cannot estop a paired session).

The servo bus itself lives behind a pluggable driver (``bridge/drivers``),
selected by the ``protocol`` field of the connect request (forced to ``mock``
under ``--mock``). Telemetry units are normalized by the drivers: °C, volts,
signed load fraction −1..1; the torque limit is a fraction 0..1.

Safety (authoritative here, so it survives a browser crash):
  * Thermal + overload watchdog — a background task reads temperature/load and
    cuts torque on every servo if either exceeds its threshold (driver defaults
    unless overridden by CLI flags).
  * Command (dead-man) watchdog — once target streaming starts, torque is cut if
    targets stop arriving for ``watchdog_ms`` (a frozen/closed browser).
  * Disconnect dead-man — torque is cut when the controlling client drops.
  * Conservative running torque limit set on connect.
  * Brownout detector — cuts torque when the bus voltage sags.

Serial I/O is blocking and the port isn't thread-safe, so all bus access runs on
a single-worker executor under a lock; the safety monitor uses the same path.
"""

from __future__ import annotations

import asyncio
import hmac
import json
import logging
import os
import secrets
import signal
import sys
import time
from collections.abc import Sequence
from concurrent.futures import ThreadPoolExecutor

import websockets

from . import drivers
from .drivers import SafetyDefaults, ServoBus, ServoGains, ServoReading, merge_gains

# Version of the JSON wire protocol. Bumped to 2 with the normalized units
# (volts / load fraction), and to 3 with the pairing token (the first frame
# must be ``auth``); the browser refuses to drive a bridge older than v3.
# Bumped to 4 with the ``watchdogMs`` field of the ``bridge`` block (this
# bridge's dead-man setting, for a two-arm group's 450 ms check; decision
# 047). The field is additive: an older client ignores it and still pairs, the
# browser still drives a v3 bridge, and a two-arm group treats a bridge that
# omits it as one it cannot check (refused).
PROTOCOL_VERSION = 4

# Human-readable bridge build version (also the pip dist version).
BRIDGE_VERSION = "3.0.0+arm"

# Browser origins allowed to open the WebSocket when no flag adds more.
DEFAULT_ALLOWED_ORIGINS: tuple[str, ...] = ("https://simulo.dev",)

# WebSocket close code sent after a failed or missing pairing (4000-4999 is
# the application range), and the ``code`` field on the error response.
CLOSE_PAIRING_FAILED = 4401
PAIRING_FAILED_CODE = "pairing_failed"
CLOSE_BUSY = 4409
BUSY_ERROR = "busy: another program controls the arm. Only one may, and the first one keeps it."

CUT_POWER = "*** TORQUE OFF NOT CONFIRMED: {}. Switch the arm's power off now. ***"
_CUT_SECONDS = 20.0  # how long a torque-off that was not confirmed is repeated

_PAIRING_REQUIRED_ERROR = (
    "pairing required: this bridge only accepts a paired client. Reload Simulo to get "
    "the current version, then enter the pairing code printed in the bridge terminal."
)
_PAIRING_REJECTED_ERROR = (
    "pairing code rejected: copy the code from the terminal where the bridge is running "
    "(it changes every time the bridge starts)."
)

# Consecutive over-threshold reads OF THE SAME SERVO required before a
# thermal/overload estop. Debounces spurious Feetech serial reads. The monitor
# polls one servo per tick (round-robin), so a sustained fault trips in
# ~ 3 × n_servos × monitor_interval (≈3.2s for 7 servos at the 0.15s default).
# A good read takes back a quarter of a bad one, so that a fault in every second
# or third read trips too.
_SAFETY_STRIKES = 3


def _strikes(before: float, bad: bool) -> float:
    return before + 1 if bad else max(0.0, before - 0.25)


def _clock_gap() -> float:
    """Grows by the time that the computer slept: one of these clocks goes on then, the other stands still."""
    return time.clock_gettime(time.CLOCK_BOOTTIME) - time.clock_gettime(time.CLOCK_MONOTONIC)


_SLEPT_S = 0.2  # more than this and the arm stood there with torque and nobody watching

# A gap this large between target writes means the stream stopped and restarted
# (mirror toggled off/on) — don't count it in the stream-health stats.
_STATS_RESET_GAP_MS = 2000.0


def say(text: str) -> None:
    """To the console. A closed terminal must not keep torque from being cut."""
    try:
        print(f"[bridge] {text}", flush=True)
    except OSError:
        pass


class _OriginRefusalFilter(logging.Filter):
    """Report a refused Origin as one console line instead of a traceback.

    Recent websockets versions log every rejected handshake as an error with
    the full stack. Any web page can trigger that, so it must not look like a
    crash. Older versions log it at debug level and print nothing.
    """

    def filter(self, record: logging.LogRecord) -> bool:
        exc = record.exc_info[1] if record.exc_info else None
        if not isinstance(exc, websockets.exceptions.InvalidOrigin):
            return True
        origin = getattr(exc, "value", None)
        print(
            f"[bridge] refused a browser page from origin {origin!r}: not on the allowlist "
            f"(--allow-origin adds one)",
            flush=True,
        )
        return False


_ORIGIN_REFUSAL_FILTER = _OriginRefusalFilter()


class BridgeServer:
    def __init__(
        self,
        mock: bool,
        *,
        max_temp: int | None = None,
        max_load: float | None = None,
        watchdog_ms: int = 700,
        torque_limit: float | None = None,
        acceleration: int | None = None,
        gains_default: ServoGains | None = None,
        gain_overrides: dict[int, ServoGains] | None = None,
        goal_speed: int | None = None,
        min_voltage: float | None = None,
        monitor_interval_s: float = 0.15,
        allowed_origins: Sequence[str] = DEFAULT_ALLOWED_ORIGINS,
        pairing_token: str | None = None,
        auth_timeout_s: float = 5.0,
    ) -> None:
        self._mock = mock
        self._allowed_origins = tuple(allowed_origins)
        self._pairing_token = pairing_token if pairing_token else secrets.token_hex(16)
        self._auth_timeout_s = auth_timeout_s
        # None = "use the driver's SafetyDefaults", resolved at connect.
        self._max_temp_override = max_temp
        self._max_load_override = max_load
        self._torque_limit_override = torque_limit
        self._acceleration_override = acceleration
        self._min_voltage_override = min_voltage
        self._watchdog_ms = watchdog_ms
        self._gains_default = gains_default
        self._gain_overrides = gain_overrides or {}
        self._goal_speed = goal_speed
        self._monitor_interval_s = monitor_interval_s
        self._lock = asyncio.Lock()
        self._executor = ThreadPoolExecutor(max_workers=1)
        # Live state (single-client local bridge; all touched on the event loop).
        self._bus: ServoBus | None = None
        self._driver_name = ""
        self._safety = SafetyDefaults()
        self._bus_open = False
        self._torque_on = False
        self._off_at: float | None = None  # when every servo had confirmed torque off, on this machine's monotonic clock
        self._watchdog_armed = False
        self._last_write = 0.0
        self._safety_tripped: str | None = None
        self._servo_ids: list[int] = []
        self._monitor_idx = 0
        self._client: object | None = None  # the one paired client
        self._want: dict[str, object] = {}  # what every servo must hold, as its readings name it
        # Target-stream health stats (reported every ~5s while streaming).
        self._stats_writes = 0
        self._stats_max_gap_ms = 0.0
        self._stats_window_start = 0.0
        self._stats_prev_write = 0.0

    # Resolved safety thresholds (CLI override, else the driver's defaults).

    @property
    def _max_temp(self) -> int:
        return self._max_temp_override if self._max_temp_override is not None else self._safety.max_temp_c

    @property
    def _max_load(self) -> float:
        return self._max_load_override if self._max_load_override is not None else self._safety.max_load_frac

    @property
    def _min_voltage(self) -> float:
        return self._min_voltage_override if self._min_voltage_override is not None else self._safety.min_voltage_v

    @property
    def pairing_token(self) -> str:
        """The pairing code a client must present before any op is accepted."""
        return self._pairing_token

    def listen(self, host: str, port: int):
        """Start listening; returns the websockets server (an async context manager)."""
        logging.getLogger("websockets.server").addFilter(_ORIGIN_REFUSAL_FILTER)
        # `None` admits clients that send no Origin header (scripts, never a
        # browser). They still have to pair.
        return websockets.serve(self._handle, host, port, origins=[None, *self._allowed_origins])

    async def serve(self, host: str, port: int) -> None:
        async with self.listen(host, port):
            mode = "MOCK (no hardware)" if self._mock else f"drivers: {', '.join(drivers.available())}"
            print(f"[bridge] v{BRIDGE_VERSION} listening on ws://{host}:{port}  —  {mode}", flush=True)
            print(f"[bridge] pairing code: {self._pairing_token}", flush=True)
            print(
                "[bridge] paste it into the Real Robot panel's \"Pairing code\" field. "
                "It changes on every start.",
                flush=True,
            )
            print(
                f"[bridge] browser origins allowed: {', '.join(self._allowed_origins) or '(none)'}",
                flush=True,
            )
            print(
                f"[bridge] safety: dead-man {self._watchdog_ms}ms; temp/load/torque thresholds "
                f"from the driver unless overridden by flags",
                flush=True,
            )
            await self.until_stopped()

    async def until_stopped(self) -> None:
        """Waits for Ctrl-C, SIGTERM or the terminal's end, then cuts torque. A bridge that is killed (SIGKILL) or loses
        its computer cannot do that: then only the arm's power switch helps."""
        stop, loop = asyncio.Event(), asyncio.get_running_loop()
        for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            loop.add_signal_handler(s, stop.set)
        await stop.wait()
        try:
            cut = await asyncio.wait_for(self._safe_estop("bridge stopped", 2.0), 3.0)
        except asyncio.TimeoutError:
            cut = False
            say(CUT_POWER.format("the servo bus hangs"))
        say("stopped")
        try:
            sys.stdout.flush()
        except OSError:
            pass
        os._exit(0 if cut else 1)  # a hung bus call would keep the process for ever

    async def _handle(self, websocket, *_: object) -> None:
        peer = getattr(websocket, "remote_address", "?")
        # Nothing below this line runs for an unpaired client: no dispatch, no
        # monitor, and no disconnect estop when it goes away.
        if not await self._authenticate(websocket):
            say(f"refused client: {peer}")
            return
        say(f"client connected: {peer}")
        monitor = asyncio.ensure_future(self._safety_monitor(websocket))
        try:
            async for raw in websocket:
                response = await self._dispatch(raw)
                await websocket.send(json.dumps(response))
        except websockets.ConnectionClosed:
            pass
        finally:
            monitor.cancel()
            try:
                await self._release("client disconnected (dead-man)", _CUT_SECONDS)
            except drivers.Unconfirmed:
                pass  # said on the console, twenty seconds long
            finally:
                self._client = None
            say(f"client disconnected: {peer}")

    async def _release(self, reason: str, seconds: float) -> None:
        """Torque off, then the bus closed: the next client starts from nothing.

        :raises Exception: whatever kept the torque-off from being confirmed
        """
        try:
            if not await self._safe_estop(reason, seconds):
                raise drivers.Unconfirmed("torque off not confirmed")
        finally:
            bus, self._bus = self._bus, None
            self._bus_open = False
            self._servo_ids = []
            if bus is not None:
                try:
                    await self._run_bus(bus.close)
                except Exception:
                    pass  # it asked for torque off once more and closed the port; what is known was said above

    # -- pairing ------------------------------------------------------------

    async def _authenticate(self, websocket) -> bool:
        """Require ``{op: "auth", token}`` as the connection's first frame.

        One attempt per connection. On success the response carries the bridge
        identification so the client can check the protocol version before it
        opens the bus. On anything else the client gets an error response with
        ``code: "pairing_failed"`` and the socket is closed with 4401.
        """
        try:
            raw = await asyncio.wait_for(websocket.recv(), self._auth_timeout_s)
        except asyncio.TimeoutError:
            await self._close_unpaired(websocket)
            return False
        except websockets.ConnectionClosed:
            return False
        req_id: object = 0
        op: object = None
        token: object = None
        try:
            msg = json.loads(raw)
        except (ValueError, TypeError):
            msg = None
        if isinstance(msg, dict):
            req_id = msg.get("reqId", 0)
            op = msg.get("op")
            token = msg.get("token")
        if (
            op == "auth"
            and isinstance(token, str)
            and hmac.compare_digest(token.encode("utf-8"), self._pairing_token.encode("utf-8"))
        ):
            if self._client is not None:
                await self._refuse(websocket, req_id, BUSY_ERROR, CLOSE_BUSY, "busy")
                return False
            self._client = websocket
            try:
                await websocket.send(json.dumps({
                    "reqId": req_id,
                    "ok": True,
                    "bridge": {
                        "version": BRIDGE_VERSION,
                        "protocolVersion": PROTOCOL_VERSION,
                        "watchdogMs": self._watchdog_ms,
                    },
                }))
            except websockets.ConnectionClosed:
                self._client = None
                return False
            return True
        error = _PAIRING_REJECTED_ERROR if op == "auth" else _PAIRING_REQUIRED_ERROR
        await self._refuse(websocket, req_id, error, CLOSE_PAIRING_FAILED, PAIRING_FAILED_CODE)
        return False

    async def _refuse(self, websocket, req_id: object, error: str, close: int, code: str) -> None:
        try:
            await websocket.send(json.dumps({"reqId": req_id, "ok": False, "code": code, "error": error}))
            await websocket.close(close, code)
        except Exception:
            pass

    async def _close_unpaired(self, websocket) -> None:
        try:
            await websocket.close(CLOSE_PAIRING_FAILED, "pairing failed")
        except Exception:
            pass

    # -- safety -------------------------------------------------------------

    async def _safety_monitor(self, websocket) -> None:
        """Periodically enforce the thermal/overload + command watchdogs.

        Health reads poll ONE servo per tick, round-robin — a full-fleet sweep
        could hold the serial bus for hundreds of ms behind USB-serial latency,
        stalling the mirror's target stream every interval (the arm lags, then
        lurches to catch up). One block read per tick is bounded at a single
        round trip, so streaming stays smooth.

        Thermal/overload trips are DEBOUNCED per servo: the condition must hold
        for `_SAFETY_STRIKES` consecutive reads of that servo before torque is
        cut. Feetech serial reads occasionally return a garbage byte under bus
        contention; a single spurious high temp/load must not estop a robot
        that's actually fine. A real fault sustains and trips in ~3s.
        """
        temp_strikes: dict[int, float] = {}
        load_strikes: dict[int, float] = {}
        low = 0.0  # readings of any servo: they share the supply
        gap = _clock_gap()
        try:
            while True:
                await asyncio.sleep(self._monitor_interval_s)
                before, gap = gap, _clock_gap()
                if self._safety_tripped is not None:
                    continue
                if self._torque_on and gap - before > _SLEPT_S:
                    await self._trip(websocket, f"the computer slept for {gap - before:.0f} s while the arm had torque")
                    continue
                # Command (dead-man) watchdog: torque on + streaming stopped.
                if self._torque_on and self._watchdog_armed:
                    idle_ms = (time.monotonic() - self._last_write) * 1000.0
                    if idle_ms > self._watchdog_ms:
                        await self._trip(websocket, f"command watchdog: no targets for {int(idle_ms)}ms")
                        continue
                if not self._bus_open or not self._servo_ids:
                    continue
                # Thermal / overload watchdog: next servo in the rotation.
                sid = self._servo_ids[self._monitor_idx % len(self._servo_ids)]
                self._monitor_idx += 1
                try:
                    readings = await self._run_bus(lambda: self._bus.read_positions([sid]))
                except Exception:
                    continue
                # A supply rail sagging under the servos' current spikes causes
                # torque dropouts (jolts), garbage register reads, and even servo
                # resets that silently revert RAM settings (torque limit,
                # goal-speed cap). So it is a stop, and so is every servo that
                # no longer holds what this bridge gave it.
                sag = _first_under_voltage(readings, self._min_voltage)
                low = _strikes(low, sag is not None)
                if sag is not None:
                    say(f"VOLTAGE SAG: servo {sag.id} bus at {sag.voltage:.1f}V (< {self._min_voltage:.1f}V). Stay away from the arm; once its power is off, check supply and wiring")
                    if low >= _SAFETY_STRIKES:
                        await self._trip(websocket, f"low voltage: servo {sag.id} at {sag.voltage:.1f} V (sustained)")
                        continue
                if self._lost(readings):  # once more, since one bad byte is not a restart
                    try:
                        lost = self._lost(await self._run_bus(lambda: self._bus.read_positions([sid])))
                    except Exception:
                        continue
                    if lost and self._safety_tripped is None:
                        await self._trip(websocket, f"servo restart: {lost}")
                        continue
                hot = _first_over_temp(readings, self._max_temp)
                over = _first_over_load(readings, self._max_load)
                temp_strikes[sid] = _strikes(temp_strikes.get(sid, 0), hot is not None)
                load_strikes[sid] = _strikes(load_strikes.get(sid, 0), over is not None)
                # Log strikes below the trip threshold so a spurious one-off read
                # (strike 1/3 that then clears) is distinguishable from a real,
                # sustained fault (climbs to 3/3) in the bridge console.
                if hot is not None and temp_strikes[sid] < _SAFETY_STRIKES:
                    say(f"temp strike {temp_strikes[sid]:g}/{_SAFETY_STRIKES}: servo {hot.id} read {hot.temperature}C")
                if over is not None and load_strikes[sid] < _SAFETY_STRIKES:
                    say(f"load strike {load_strikes[sid]:g}/{_SAFETY_STRIKES}: servo {over.id} read {over.load:.2f}")
                if hot is not None and temp_strikes[sid] >= _SAFETY_STRIKES:
                    await self._trip(websocket, f"overheat: servo {hot.id} at {hot.temperature}C (sustained)")
                    continue
                if over is not None and load_strikes[sid] >= _SAFETY_STRIKES:
                    await self._trip(websocket, f"overload: servo {over.id} load {over.load:.2f} (sustained)")
        except asyncio.CancelledError:
            pass

    async def _trip(self, websocket, reason: str) -> None:
        self._safety_tripped = reason
        self._watchdog_armed = False
        cut = await self._safe_estop(reason)
        say(f"*** SAFETY ESTOP *** {reason}")
        try:
            await websocket.send(json.dumps({"event": "safety_estop", "reason": reason}))
        except Exception:
            pass
        if not cut:
            await self._safe_estop(reason, _CUT_SECONDS)

    async def _safe_estop(self, _reason: str, seconds: float = 0.0) -> bool:
        """Torque off, asked for again until every servo confirms it or ``seconds`` have passed. Says on the console what is not known."""
        self._torque_on = False
        self._watchdog_armed = False
        if not self._bus_open:
            return True
        end, told = time.monotonic() + seconds, False
        while True:
            try:
                bus = self._bus
                if bus is None:
                    return True
                await self._run_bus(lambda: bus.set_torque(False, []))
                self._off_at = self._off_at or time.monotonic()
                if told:
                    say("torque off confirmed now")
                return True
            except Exception as exc:
                if not told:
                    say(CUT_POWER.format(exc))
                    told = True
            if time.monotonic() >= end:
                return False
            await asyncio.sleep(0.1)

    def _lost(self, readings: list[ServoReading]) -> str | None:
        """What a servo no longer holds of what this bridge gave it, or None."""
        for r in readings:
            for name, want in {**self._want, "torque": self._torque_on}.items():
                have = getattr(r, name)
                if have is not None and abs(have - want) > 1e-6:
                    return f"servo {r.id} has {name.replace('limit', 'torque limit')} {have} instead of {want}"
        return None

    async def _run_bus(self, fn):
        async with self._lock:
            loop = asyncio.get_event_loop()
            return await loop.run_in_executor(self._executor, fn)

    # -- request dispatch ---------------------------------------------------

    async def _dispatch(self, raw: str | bytes) -> dict[str, object]:
        try:
            msg = json.loads(raw)
        except (ValueError, TypeError):
            return {"reqId": 0, "ok": False, "error": "invalid JSON"}
        req_id = msg.get("reqId", 0)
        op = msg.get("op")

        # While tripped, refuse anything that could re-energize or drive motion.
        if self._safety_tripped is not None:
            if op == "write_targets" or (op == "set_torque" and msg.get("enable")):
                return {"reqId": req_id, "ok": False, "error": f"safety tripped: {self._safety_tripped}"}

        try:
            payload = await self._run_op(op, msg)
            return {"reqId": req_id, "ok": True, **payload}
        except Exception as exc:
            return {"reqId": req_id, "ok": False, "error": str(exc)}

    async def _run_op(self, op: str, msg: dict) -> dict[str, object]:
        if op == "connect":
            ids = list(msg.get("servoIds", []))
            if self._bus is not None:
                raise RuntimeError("the arm is connected already: one connect per client")
            protocol = "mock" if self._mock else str(msg.get("protocol") or "feetech-sts")
            bus = drivers.create(protocol)  # raises for unknown protocols, and without the owner
            self._bus = bus
            self._driver_name = protocol
            self._safety = bus.spec().safety
            try:
                servos = await self._run_bus(lambda: self._connect(msg["port"], int(msg["baud"]), ids))
                offsets = await self._run_bus(lambda: self._bus.read_homing_offsets(ids))
                loop = await self._run_bus(lambda: self._bus.read_loop(ids))
            except BaseException:
                self._bus = None
                try:
                    await self._run_bus(bus.close)
                except Exception:
                    pass
                raise
            self._bus_open = True
            self._safety_tripped = None
            self._torque_on = False
            self._watchdog_armed = False
            self._servo_ids = ids
            self._monitor_idx = 0
            servo_json: list[dict[str, object]] = []
            for s in servos:
                entry = s.to_json()
                if s.id in offsets:
                    entry["homingOffset"] = offsets[s.id]
                if s.id in loop:
                    entry["loop"] = list(loop[s.id])
                servo_json.append(entry)
            return {
                "servos": servo_json,
                "bridge": {
                    "version": BRIDGE_VERSION,
                    "driver": self._driver_name,
                    "protocolVersion": PROTOCOL_VERSION,
                    "watchdogMs": self._watchdog_ms,
                    "maxLoad": self._max_load,
                    "minVoltage": self._min_voltage,
                    "reading": getattr(self._bus, "mode", "simulated"),
                    **self._want,
                },
            }
        if op == "disconnect":
            await self._release("client says goodbye", 2.0)
            return {}
        if self._bus is None:
            raise RuntimeError("not connected (no bus open)")
        if op == "list_servos":
            servos = await self._run_bus(lambda: self._bus.ping(list(msg.get("ids", []))))
            return {"servos": [s.to_json() for s in servos]}
        if op == "read_state":
            readings = await self._run_bus(lambda: self._bus.read_positions(list(msg.get("ids", []))))
            return {"servos": [r.to_json() for r in readings]}
        if op == "write_targets":
            targets = {int(t["id"]): int(t["ticks"]) for t in msg.get("targets", [])}
            await self._run_bus(lambda: self._bus.write_positions(targets))
            self._last_write = time.monotonic()
            self._watchdog_armed = True  # arm dead-man once streaming begins
            self._track_stream_stats(self._last_write)
            return {}
        if op == "set_torque":
            enable = bool(msg["enable"])
            if enable and msg.get("ids"):
                raise ValueError("torque comes on for the whole arm or not at all")
            try:
                await self._run_bus(lambda: self._bus.set_torque(enable, list(msg.get("ids", []))))
            except Exception:
                await self._safe_estop("torque was not confirmed", 1.0)
                raise
            self._torque_on = self._watchdog_armed = enable  # goals have to follow at once
            self._last_write = time.monotonic()
            self._off_at = None if enable else self._off_at or time.monotonic()
            return {}
        if op == "estop":
            self._torque_on = False
            self._watchdog_armed = False
            await self._run_bus(lambda: self._bus.set_torque(False, []))
            self._off_at = self._off_at or time.monotonic()
            return {"torqueOffAt": self._off_at}
        raise ValueError(f"unknown op: {op!r}")

    def _track_stream_stats(self, now: float) -> None:
        """Report bus-side target cadence every ~5s while streaming.

        This is the ground truth for "is the arm getting consistent updates" —
        the browser's Hz diagnostic only measures what it *sends*; this measures
        what actually reached the serial bus. Healthy: writes/s ≈ the sim rate
        and max gap ≲ 2 frames. A large max gap here with a smooth browser-side
        stream means something is stalling the bridge/bus.
        """
        gap_ms = (now - self._stats_prev_write) * 1000.0 if self._stats_prev_write else 0.0
        self._stats_prev_write = now
        if gap_ms > _STATS_RESET_GAP_MS or self._stats_window_start == 0.0:
            # Stream (re)started — begin a fresh window, don't count idle time.
            self._stats_window_start = now
            self._stats_writes = 0
            self._stats_max_gap_ms = 0.0
            return
        self._stats_writes += 1
        self._stats_max_gap_ms = max(self._stats_max_gap_ms, gap_ms)
        elapsed = now - self._stats_window_start
        if elapsed >= 5.0:
            rate = self._stats_writes / elapsed
            say(f"target stream: {rate:.1f} writes/s to bus, max gap {self._stats_max_gap_ms:.0f}ms")
            self._stats_window_start = now
            self._stats_writes = 0
            self._stats_max_gap_ms = 0.0

    def _connect(self, port: str, baud: int, ids: list[int]):
        servos = self._bus.open(port, baud, ids)
        silent = sorted(set(ids) - {s.id for s in servos})
        if silent:
            raise RuntimeError(f"servos {silent} do not answer")
        torque_frac = (
            self._torque_limit_override
            if self._torque_limit_override is not None
            else self._safety.torque_limit_frac
        )
        accel = (
            self._acceleration_override
            if self._acceleration_override is not None
            else self._safety.acceleration
        )
        say(
            f"driver {self._driver_name}: torque limit {torque_frac:.0%}, accel {accel}, speed cap {self._goal_speed}, "
            f"estop >= {self._max_temp}C, |load| >= {self._max_load:.0%} or < {self._min_voltage:.1f}V, "
            f"readings: {getattr(self._bus, 'mode', 'simulated')}"
        )
        # Cap running torque, acceleration and speed before anything can move. A servo that does not confirm them
        # raises, and the arm stays off.
        self._want = {"limit": round(torque_frac, 3), "acceleration": accel}
        self._bus.set_torque_limit(torque_frac, ids)
        self._bus.set_acceleration(accel, ids)
        if self._goal_speed is not None:
            self._bus.set_goal_speed(self._goal_speed, ids)
            self._want["speed"] = self._goal_speed
        try:
            self._apply_gains(ids)
        except Exception as exc:
            say(f"gain setup failed: {exc}")
        return servos

    def _apply_gains(self, ids: list[int]) -> None:
        """Log current P/D/I gains, apply configured ones, log the read-back.

        Gains are EEPROM registers — changes persist across servo power cycles,
        so the pre-change values are always logged here for manual restore.
        Runs during connect, while torque is still off (Feetech ignores EEPROM
        writes under torque).
        """
        current = self._bus.read_gains(ids)
        for sid in ids:
            if sid in current:
                print(f"[bridge] servo {sid} gains {_fmt_gains(current[sid])}", flush=True)
        effective: dict[int, ServoGains] = {}
        for sid in ids:
            g = merge_gains(self._gains_default, self._gain_overrides.get(sid))
            if g is not None and not g.is_empty():
                effective[sid] = g
        if not effective:
            return
        self._bus.write_gains(effective)
        updated = self._bus.read_gains(list(effective))
        for sid in effective:
            print(
                f"[bridge] servo {sid} gains {_fmt_gains(current.get(sid))} -> "
                f"{_fmt_gains(updated.get(sid))} (EEPROM: persists across power cycles)",
                flush=True,
            )


def _fmt_gains(gains: tuple[int, int, int] | None) -> str:
    if gains is None:
        return "P=? D=? I=?"
    return f"P={gains[0]} D={gains[1]} I={gains[2]}"


def _first_over_temp(readings: list[ServoReading], limit: int) -> ServoReading | None:
    for r in readings:
        if r.temperature is not None and r.temperature >= limit:
            return r
    return None


def _first_over_load(readings: list[ServoReading], limit: float) -> ServoReading | None:
    for r in readings:
        if r.load is not None and abs(r.load) >= limit:
            return r
    return None


def _first_under_voltage(readings: list[ServoReading], min_volts: float) -> ServoReading | None:
    for r in readings:
        if r.voltage is not None and 0 < r.voltage < min_volts:
            return r
    return None
