"""Feetech STS/SCS serial-bus driver (via ``scservo_sdk``).

The reference driver for the bridge's driver interface. All Feetech register
addresses and unit conventions live HERE and nowhere else; telemetry is
normalized at this boundary (°C / volts / signed load fraction — see
``drivers.base``).

Driver-native (non-portable) passthroughs, per the base contract:
  * ``set_acceleration`` — register 41, units ≈100 steps/s², 0 = unlimited
  * ``set_goal_speed`` — register 46, ticks/s, RAM, 0 = unlimited
  * gains — registers 21/22/23 (P/D/I), EEPROM, factory 32/32/0; this copy only reads them

Changed in this copy (arm/sources.json):
  * the owner's guard (``allowed``) stands in front of the serial port and of torque, and only then is the servo kit opened, which
    lies in a folder that is on no path (arm/kit.py);
  * nothing that matters for safety is taken for done before the servo's register was read back. Torque goes off in one
    packet for all servos, then every servo is asked, and whoever still has torque or does not answer is written to again;
  * every reading also brings torque, torque limit, acceleration and goal speed, which a servo loses when it restarts.
    That is one read of registers 40 to 63. UNTESTED on a real servo: if one refuses it, "short" reading is used. It brings 56 to 63 of every
    servo and 40 to 49 of one servo at a time, the one that was asked longest ago, or again the one that just said something new. ``mode``
    says which reading was chosen, and the reply to ``connect`` passes it on.

``protocol_end`` selects the wire variant: 0 = STS (tested on STS3215/3095),
1 = SCS (same control table; UNTESTED against real SCS hardware).
"""

from __future__ import annotations

from .base import DriverSpec, SafetyDefaults, ServoGains, ServoInfo, ServoReading, Unconfirmed

# Feetech STS/SMS control table (byte addresses).
_ADDR_POSITION_P_GAIN = 21  # 1 byte, EEPROM (factory 32)
_ADDR_POSITION_D_GAIN = 22  # 1 byte, EEPROM (factory 32)
_ADDR_POSITION_I_GAIN = 23  # 1 byte, EEPROM (factory 0)
_LOOP = 7  # bytes from the P gain to the second dead zone: P, D, I, starting force (2 bytes), dead zones to either side
_ADDR_HOMING_OFFSET = 31  # 2 bytes, EEPROM, sign-magnitude (bit 11 = sign)
_ADDR_OPERATING_MODE = 33  # 1 byte, EEPROM (0 = position)
_ADDR_TORQUE_ENABLE = 40
_ADDR_ACCELERATION = 41  # 1 byte, running accel (units ~100 steps/s²; 0 = unlimited)
_ADDR_GOAL_POSITION = 42  # 2 bytes
_ADDR_GOAL_SPEED = 46  # 2 bytes, RAM, profile velocity in steps/s (0 = unlimited)
_ADDR_TORQUE_LIMIT = 48  # 2 bytes, RAM (0-1000 = 0-100% of max); resets on power cycle
_ADDR_PRESENT_POSITION = 56  # 2 bytes (block read start: pos/speed/load/voltage/temp)
_ADDR_PRESENT_LOAD = 60  # 2 bytes (within the block read)
_ADDR_PRESENT_VOLTAGE = 62  # 1 byte, decivolts
_ADDR_PRESENT_TEMPERATURE = 63  # 1 byte, °C

_PRESENT, _SETTINGS = 8, 10  # bytes of the block reads: 56-63 and 40-49
_WIDE = _ADDR_PRESENT_POSITION + _PRESENT - _ADDR_TORQUE_ENABLE  # both in one read
_TRIES = 3  # of one write or one read-back
_SNAP_TICKS = 60  # a goal further than this (5 degrees) from where the joint stands makes it jump when torque comes on

# Raw unit scales normalized at this boundary.
_LOAD_FULL_SCALE = 1000.0  # sign-magnitude ±1000 = ±100%
_VOLTAGE_SCALE = 10.0  # register is decivolts

_FEETECH_SAFETY = SafetyDefaults(
    max_temp_c=65,  # STS runs 45-60°C normally; its own shutdown is ~70°C
    max_load_frac=0.9,
    torque_limit_frac=0.6,
    acceleration=50,
    min_voltage_v=9.5,  # brownout warn threshold for a 12V system
)


def allowed(protocol: str, port: str | None = None, torque: bool = False) -> None:
    """The owner's guard. The import fails where this package is not ``arm.bridge``, and then nothing opens either.

    :raises PermissionError: unless the owner started the bridge for this port, and for torque has passed the joint check
    """
    try:
        from ...setup import guard_bus
    except ImportError:
        raise PermissionError("this copy of the bridge drives a real arm only through python -m arm.run bridge") from None
    guard_bus(protocol, port, torque)


class FeetechBus:
    """Real Feetech bus via ``scservo_sdk``, from the folder of arm/kit.py."""

    def __init__(self, protocol_end: int = 0, name: str = "feetech-sts") -> None:
        self._protocol_end = protocol_end
        self._name = name
        self._port = None
        self._packet = None
        self._ids: list[int] = []
        self._wide = True
        self._calls = 0
        self._asked: dict[int, int] = {}  # short reading: when each servo's settings were last asked for, in calls
        self._said: dict[int, dict[str, object]] = {}  # and what it said then

    def spec(self) -> DriverSpec:
        return DriverSpec(name=self._name, safety=_FEETECH_SAFETY)

    # -- one register, confirmed ----------------------------------------------

    def _fresh(self) -> None:
        """Before every packet. The kit (feetech-servo-sdk 1.0.0) marks its port as in use and leaves the mark when a write
        raises, as after a pulled plug; from then on it refuses every packet by a return code alone. And an answer that
        came too late would be read as the answer to the next question."""
        self._port.is_using = False
        self._port.ser.reset_input_buffer()

    def _put(self, sid: int, addr: int, value: int, size: int = 1) -> bool:
        """Write until the servo acknowledges. Its answer is not proof: ``_get`` is."""
        from scservo_sdk import COMM_SUCCESS

        write = self._packet.write1ByteTxRx if size == 1 else self._packet.write2ByteTxRx
        for _ in range(_TRIES):
            self._fresh()
            if write(self._port, sid, addr, value)[0] == COMM_SUCCESS:
                return True
        return False

    def _get(self, sid: int, addr: int, size: int, tries: int = _TRIES) -> list[int] | None:
        from scservo_sdk import COMM_SUCCESS

        for _ in range(tries):
            self._fresh()
            data, comm, _err = self._packet.readTxRx(self._port, sid, addr, size)
            if comm == COMM_SUCCESS and len(data) >= size:
                return [int(b) for b in data]
        return None

    def _keep(self, what: str, addr: int, value: int, size: int, ids: list[int]) -> None:
        """Write a register of every servo and read it back.

        :raises Unconfirmed: naming the servos that hold something else or do not answer
        """
        wrong = []
        for sid in ids or self._ids:
            for _ in range(_TRIES):
                self._put(sid, addr, value, size)
                got = self._get(sid, addr, size)
                if got is not None and sum(b << (8 * k) for k, b in enumerate(got)) == value:
                    break
            else:
                wrong.append(f"servo {sid} says {got} after {value} was written")
        if wrong:
            raise Unconfirmed(f"{what} not confirmed: " + "; ".join(wrong))

    def open(self, port: str, baud: int, ids: list[int]) -> list[ServoInfo]:
        allowed(self._name, port)
        from ...kit import load  # asks the same guard once more, whoever calls it

        load(self._name, port)
        from scservo_sdk import PacketHandler, PortHandler

        self._port = PortHandler(port)
        self._packet = PacketHandler(self._protocol_end)
        if not self._port.openPort():
            raise RuntimeError(f"failed to open serial port {port}")
        if not self._port.setBaudRate(baud):
            raise RuntimeError(f"failed to set baud {baud} on {port}")
        self._ids = list(ids)
        self.set_torque(False, ids)  # an earlier program may have left the arm powered
        # Ensure every joint is in POSITION mode before anything can be
        # commanded. Operating_Mode is EEPROM, so torque must be off to
        # change it, and it is only written where it is not 0 already.
        for sid in ids:
            if self._get(sid, _ADDR_OPERATING_MODE, 1) != [0]:
                self._keep("position mode", _ADDR_OPERATING_MODE, 0, 1, [sid])
        self._wide = all(self._get(sid, _ADDR_TORQUE_ENABLE, _WIDE) is not None for sid in ids)
        self._asked, self._said = {}, {}
        return self.ping(ids)

    @property
    def mode(self) -> str:
        """How servos are read: "wide", or "short" if one of them refused the wide read."""
        return "wide" if self._wide else "short"

    def close(self) -> None:
        if self._port is not None:
            try:
                self.set_torque(False, self._ids)
            finally:
                self._port.closePort()
                self._port = None
                self._packet = None

    def ping(self, ids: list[int]) -> list[ServoInfo]:
        from scservo_sdk import COMM_SUCCESS

        found: list[ServoInfo] = []
        for sid in (ids or self._ids):
            self._fresh()
            _model, comm, _err = self._packet.ping(self._port, sid)
            if comm == COMM_SUCCESS:  # an alarm in the answer is for the safety monitor
                found.append(ServoInfo(id=sid, model="STS" if self._protocol_end == 0 else "SCS"))
        return found

    def read_positions(self, ids: list[int]) -> list[ServoReading]:
        from scservo_sdk import COMM_SUCCESS

        out: list[ServoReading] = []
        self._calls += 1
        turn = min(ids or self._ids, key=lambda sid: self._asked.get(sid, 0))
        for sid in (ids or self._ids):
            # One block read (position..temperature, addr 56-63) per servo
            # instead of four register round trips — each round trip can cost
            # up to ~16ms of USB-serial latency, and reads share the bus with
            # the mirror's target stream. The servo error byte is deliberately
            # NOT checked: it carries alarm flags (overload/overheat), and the
            # safety monitor must still see readings from a faulting servo.
            self._fresh()
            first, size = (_ADDR_TORQUE_ENABLE, _WIDE) if self._wide else (_ADDR_PRESENT_POSITION, _PRESENT)
            data, comm, _err = self._packet.readTxRx(self._port, sid, first, size)
            if comm != COMM_SUCCESS or len(data) < size:
                continue
            settings = {}
            if self._wide:
                settings, data = _settings(data), data[-_PRESENT:]
            elif sid == turn:  # one servo per call, so that no call takes twice as long
                more = self._get(sid, _ADDR_TORQUE_ENABLE, _SETTINGS, 1)
                settings = {} if more is None else _settings(more)
                # Something new, or no answer: the same servo once more in the next call, so that a restart does not wait for a whole round.
                new, self._said[sid] = settings != self._said.get(sid), settings
                self._asked[sid] = 0 if new and self._asked.get(sid) else self._calls
            out.append(
                ServoReading(
                    id=sid,
                    ticks=int(data[0] | (data[1] << 8)),
                    load=_signed_load(int(data[4] | (data[5] << 8))) / _LOAD_FULL_SCALE,
                    voltage=float(data[6]) / _VOLTAGE_SCALE,
                    temperature=int(data[7]),
                    **settings,
                )
            )
        return out

    def write_positions(self, targets: dict[int, int]) -> None:
        from scservo_sdk import COMM_SUCCESS, GroupSyncWrite

        if not targets:
            return
        # One broadcast packet for the whole frame, with NO per-servo response
        # (sync write is fire-and-forget). Per-servo write2ByteTxRx waits for
        # each servo's reply, so a 7-servo frame cost 7 serial round trips —
        # behind USB-serial read latency that stalls the target stream and the
        # arm lags then lurches to catch up.
        group = GroupSyncWrite(self._port, self._packet, _ADDR_GOAL_POSITION, 2)
        for sid, ticks in targets.items():
            value = int(ticks) & 0xFFFF
            group.addParam(sid, [value & 0xFF, (value >> 8) & 0xFF])
        self._fresh()
        if group.txPacket() != COMM_SUCCESS:
            raise OSError("goals could not be sent")

    def set_torque(self, enable: bool, ids: list[int]) -> None:
        """All servos in one packet, which none of them answers; then each is asked, and written to again if need be.

        :raises Unconfirmed: naming the servos whose torque nobody can vouch for
        """
        from scservo_sdk import GroupSyncWrite

        ids, value = list(ids or self._ids), 1 if enable else 0
        if enable:
            allowed(self._name, torque=True)
            for sid in ids:
                self._no_jump(sid)
                if not self._wide:  # what it holds before the first reading with torque, or a restart just after would not look new
                    more = self._get(sid, _ADDR_TORQUE_ENABLE, _SETTINGS)
                    if more is not None:
                        self._said[sid], self._asked[sid] = _settings(more), max(1, self._calls)
        group = GroupSyncWrite(self._port, self._packet, _ADDR_TORQUE_ENABLE, 1)
        for sid in ids:
            group.addParam(sid, [value])
        self._fresh()
        group.txPacket()  # whether it went out shows in the answers below
        left = [sid for sid in ids if self._get(sid, _ADDR_TORQUE_ENABLE, 1, 1) != [value]]
        for sid in left:
            self._put(sid, _ADDR_TORQUE_ENABLE, value)
        left = [sid for sid in left if self._get(sid, _ADDR_TORQUE_ENABLE, 1) != [value]]
        if left and enable:
            self.set_torque(False, ids)  # half an arm would fall over its own strong half
        if left:
            raise Unconfirmed(f"torque {'on' if enable else 'off'} not confirmed by servos {left}")
        self._said = {sid: {**said, "torque": enable} if said else said for sid, said in self._said.items()}

    def _no_jump(self, sid: int) -> None:
        """Goals travel in packets that no servo answers. A lost one would leave an old goal, and the joint would jump there."""
        got = self._get(sid, _ADDR_GOAL_POSITION, _ADDR_PRESENT_POSITION + 2 - _ADDR_GOAL_POSITION) if self._wide else None
        if got is None:
            a, b = self._get(sid, _ADDR_GOAL_POSITION, 2), self._get(sid, _ADDR_PRESENT_POSITION, 2)
            if a is None or b is None:
                raise Unconfirmed(f"torque stays off: servo {sid} does not say where its goal is")
            got = [*a, *b]
        goal, here = got[0] | (got[1] << 8), got[-2] | (got[-1] << 8)
        if abs(goal - here) > _SNAP_TICKS:
            raise Unconfirmed(f"torque stays off: servo {sid} stands at {here} but its goal is {goal}, so it would jump")

    def set_torque_limit(self, fraction: float, ids: list[int]) -> None:
        # Conservative running torque cap (RAM register, resets on power cycle).
        self._keep("torque limit", _ADDR_TORQUE_LIMIT, max(0, min(1000, int(round(fraction * 1000)))), 2, ids)

    def set_acceleration(self, value: int, ids: list[int]) -> None:
        # Servo-level acceleration cap (lower = gentler ramps).
        self._keep("acceleration", _ADDR_ACCELERATION, max(0, min(254, int(value))), 1, ids)

    def read_homing_offsets(self, ids: list[int]) -> dict[int, int]:
        out: dict[int, int] = {}
        for sid in (ids or self._ids):
            raw = self._get(sid, _ADDR_HOMING_OFFSET, 2)
            if raw is not None:
                out[sid] = _signed_offset(raw[0] | (raw[1] << 8))
        return out

    def read_gains(self, ids: list[int]) -> dict[int, tuple[int, int, int]]:
        out: dict[int, tuple[int, int, int]] = {}
        for sid in (ids or self._ids):
            vals = [self._get(sid, addr, 1) for addr in (_ADDR_POSITION_P_GAIN, _ADDR_POSITION_D_GAIN, _ADDR_POSITION_I_GAIN)]
            if None not in vals:
                out[sid] = (vals[0][0], vals[1][0], vals[2][0])
        return out

    def read_loop(self, ids: list[int]) -> dict[int, tuple[float, ...]]:
        """P, D, I and both dead zones in one read (registers 21 to 27). Reads only. A servo that does not answer is left out."""
        out: dict[int, tuple[float, ...]] = {}
        for sid in (ids or self._ids):
            got = self._get(sid, _ADDR_POSITION_P_GAIN, _LOOP)
            if got is not None:
                out[sid] = (got[0], got[1], got[2], got[5], got[6])
        return out

    def write_gains(self, gains: dict[int, ServoGains]) -> None:
        # They live in EEPROM and would outlast this program. Nothing in this project needs them changed.
        raise PermissionError("this copy of the bridge never writes servo gains")

    def set_goal_speed(self, value: int, ids: list[int]) -> None:
        # Profile-velocity cap applied to every subsequent goal write (RAM).
        self._keep("goal speed", _ADDR_GOAL_SPEED, max(0, min(0x7FFF, int(value))), 2, ids)


def _settings(data: list[int]) -> dict[str, object]:
    """Registers 40 to 49: torque, acceleration, goal position, goal time, goal speed, torque limit."""
    return {
        "torque": data[0] != 0,
        "acceleration": int(data[1]),
        "speed": int(data[6] | (data[7] << 8)),
        "limit": int(data[8] | (data[9] << 8)) / 1000.0,
    }


def _signed_load(raw: int) -> int:
    """Feetech load is sign-magnitude in bit 10 of the 2-byte value."""
    magnitude = raw & 0x3FF
    return -magnitude if raw & 0x400 else magnitude


def _signed_offset(raw: int) -> int:
    """Feetech Homing_Offset is sign-magnitude in bit 11 of the 2-byte value."""
    magnitude = raw & 0x7FF
    return -magnitude if raw & 0x800 else magnitude
