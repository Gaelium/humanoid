"""Requests to the arm bridge with short timeouts and typed failures.

``Link`` is bimanual-fold's BridgeClient (arm/bf/capture.py). It never reconnects: the bridge's ``connect``
request clears the bridge's own safety trip, so only the owner may repeat it.
``Direct`` answers the same requests from a bus object in this process on a made-up clock. Predictions use it:
the arm code, the controller and the physics are the ones behind the socket, only faster than real time.
"""
import json
import threading
import time

from .bf.capture import MAX_FRAME_BYTES, BridgeClient, BridgeError, SafetyStop, _WsTransport


# What the bridge must run with. ``python -m arm.run bridge`` and the mock start it so, and arm.robot refuses any other bridge.
# speed: ticks/s that a servo may move at most, 0.86 rad/s. No goal here moves faster than 0.8 rad/s, and a joint that runs away because
# its encoder sticks is held to this.
BRIDGE = dict(watchdogMs=450, limit=.6, maxLoad=.55, speed=560, acceleration=50, minVoltage=9.5)
DUTY = .17              # share of full voltage per radian that a servo is off, for each unit of its P value. That share is what it reports as its load. An oscilloscope at an STS3215 said 0.166 to 0.178 (BAM), a
#                         firmware that was read back 0.163 (P/4 thousandths per tick). For the STS3095 it is assumed: same family, same registers
SLOW_S = 5.             # opening the port, finding seven servos and reading their gains
CUT_S = .8              # torque off is one packet, then every servo is asked; a silent one costs 0.2 s
UNKNOWN = "not confirmed"       # the bridge's word for servos that did not say what became of a write (drivers/base.py, Unconfirmed)


class LinkError(Exception):
    """``reason`` is one of rig.api.STOPS. ``refused``: the bridge answered that the bus call failed, so a
    torque-off that raises this did not reach the servos. Otherwise nobody knows, also when a servo did not confirm it."""

    def __init__(self, reason, detail, refused=False):
        super().__init__(f"{reason}: {detail}")
        self.reason, self.detail, self.refused = reason, detail, refused


def why_tripped(text):
    """Stop reason behind the bridge's own words (arm/bridge/server.py, _safety_monitor)."""
    for word, reason in (("overheat", "overtemp"), ("overload", "overload"), ("watchdog", "deadman"),
                         ("disconnected", "disconnect"), ("slept", "deadman"), ("voltage", "low_voltage"), ("servo restart", "servo_restart")):
        if word in text:
            return reason
    return "internal"


class Link(BridgeClient):
    def __init__(self, url, token, transport=None, timeout=.25, clock=time.monotonic):
        self.clock = clock
        self.gate, self.shouted = threading.Lock(), False
        if transport is None:
            from websockets.sync.client import connect
            transport = _WsTransport(connect(url, open_timeout=5., max_size=MAX_FRAME_BYTES))
        super().__init__(url, token, transport=transport, timeout=5.)
        self.timeout = timeout

    def request(self, op, timeout=None, **payload):
        self._req += 1
        rid = self._req
        limit = timeout or (SLOW_S if op in ("auth", "connect") else CUT_S if op in ("estop", "set_torque") else self.timeout)
        end = self.clock() + limit
        tripped = None
        try:
            with self.gate:
                if self.shouted and op in ("write_targets", "set_torque"):
                    raise LinkError("owner_key", "stop key")        # a goal after torque off might wake a servo again
                self.t.send(json.dumps({"reqId": rid, "op": op, **payload}))
            while True:
                msg = json.loads(self.t.recv(max(1e-3, end - self.clock())))
                if msg.get("event") == "safety_estop":
                    self.safety_reason = tripped = str(msg.get("reason", ""))
                    if op != "estop":           # an estop still wants its own answer
                        raise LinkError(why_tripped(tripped), f"bridge: {tripped}")
                elif msg.get("reqId") == rid:
                    break
                if self.clock() > end:
                    raise TimeoutError
        except TimeoutError:
            raise LinkError("bus_hang", f"no answer to {op} within {limit:.2f} s") from None
        except (OSError, EOFError) as e:
            raise LinkError("disconnect", f"{op}: {e!r}") from None
        except Exception as e:
            if type(e).__module__.startswith("websockets"):
                raise LinkError("disconnect", f"{op}: {type(e).__name__}") from None
            raise
        if not msg.get("ok"):
            text = str(msg.get("error"))
            if "safety tripped" in text:
                raise LinkError(why_tripped(text), f"bridge: {text}")
            raise LinkError("bus_error", f"{op}: {text}", refused=UNKNOWN not in text)
        return msg

    def shout_estop(self):
        """Ask for torque off without waiting for the answer, from another thread. No goal can follow it."""
        with self.gate:
            self.shouted = True
            self.t.send(json.dumps({"reqId": -1, "op": "estop"}))

    def close(self):
        try:
            self.request("disconnect")
        except (LinkError, BridgeError, SafetyStop):
            pass
        try:
            self.t.close()
        except Exception:
            pass


class Clock:
    """Made-up time for runs without a socket."""

    def __init__(self):
        self.t = 0.

    def __call__(self):
        return self.t

    def sleep(self, s):
        self.t += max(0., s)


class Direct:
    """Transport that answers from ``bus`` at once and lets the answer cost ``cost(op)`` seconds of ``clock``."""

    def __init__(self, bus, clock, cost):
        self.bus, self.clock, self.cost, self.out, self.off = bus, clock, cost, [], None

    def send(self, text):
        m = json.loads(text)
        op, out = m["op"], {}
        self.clock.sleep(.5 * self.cost(op))
        try:
            self._do(op, m, out)
            ok = dict(ok=True, bridge=dict(protocolVersion=4, driver="mock", reading="simulated", **BRIDGE), **out)
        except OSError as e:
            ok = dict(ok=False, error=str(e))
        self.clock.sleep(.5 * self.cost(op))
        self.out.append(json.dumps(dict(ok, reqId=m["reqId"])))

    def _do(self, op, m, out):
        if op == "connect":
            servos = self.bus.open(m["port"], m["baud"], m["servoIds"])
            loop = self.bus.read_loop(m["servoIds"])
            out["servos"] = [dict(s.to_json(), loop=loop[s.id]) for s in servos]
            self.bus.set_torque_limit(BRIDGE["limit"], m["servoIds"])
            self.bus.set_acceleration(BRIDGE["acceleration"], m["servoIds"])
            self.bus.set_goal_speed(BRIDGE["speed"], m["servoIds"])
        elif op == "read_state":
            out["servos"] = [r.to_json() for r in self.bus.read_positions(m["ids"])]
        elif op == "write_targets":
            self.bus.write_positions({x["id"]: x["ticks"] for x in m["targets"]})
        elif op in ("set_torque", "estop"):
            self.bus.set_torque(bool(m.get("enable")), [])
            self.off = None if m.get("enable") else self.clock() if self.off is None else self.off
            out["torqueOffAt"] = self.off
        elif op == "disconnect":
            self.bus.close()

    def recv(self, timeout):
        return self.out.pop(0)

    def close(self):
        pass
