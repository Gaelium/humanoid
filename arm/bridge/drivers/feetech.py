"""Feetech STS/SCS serial-bus driver (via ``scservo_sdk``).

The reference driver for the bridge's driver interface. All Feetech register
addresses and unit conventions live HERE and nowhere else; telemetry is
normalized at this boundary (°C / volts / signed load fraction — see
``drivers.base``).

Driver-native (non-portable) passthroughs, per the base contract:
  * ``set_acceleration`` — register 41, units ≈100 steps/s², 0 = unlimited
  * ``set_goal_speed`` — register 46, ticks/s, RAM, 0 = unlimited
  * gains — registers 21/22/23 (P/D/I), EEPROM, factory 32/32/0

``protocol_end`` selects the wire variant: 0 = STS (tested on STS3215/3095),
1 = SCS (same control table; UNTESTED against real SCS hardware).
"""

from __future__ import annotations

from .base import DriverSpec, SafetyDefaults, ServoGains, ServoInfo, ServoReading

# Feetech STS/SMS control table (byte addresses).
_ADDR_POSITION_P_GAIN = 21  # 1 byte, EEPROM (factory 32)
_ADDR_POSITION_D_GAIN = 22  # 1 byte, EEPROM (factory 32)
_ADDR_POSITION_I_GAIN = 23  # 1 byte, EEPROM (factory 0)
_ADDR_HOMING_OFFSET = 31  # 2 bytes, EEPROM, sign-magnitude (bit 11 = sign)
_ADDR_OPERATING_MODE = 33  # 1 byte, EEPROM (0 = position)
_ADDR_TORQUE_ENABLE = 40
_ADDR_ACCELERATION = 41  # 1 byte, running accel (units ~100 steps/s²; 0 = unlimited)
_ADDR_GOAL_POSITION = 42  # 2 bytes
_ADDR_GOAL_SPEED = 46  # 2 bytes, RAM, profile velocity in steps/s (0 = unlimited)
_ADDR_TORQUE_LIMIT = 48  # 2 bytes, RAM (0-1000 = 0-100% of max); resets on power cycle
_ADDR_LOCK = 55  # 1 byte: 0 = EEPROM writable, 1 = locked
_ADDR_PRESENT_POSITION = 56  # 2 bytes (block read start: pos/speed/load/voltage/temp)
_ADDR_PRESENT_LOAD = 60  # 2 bytes (within the block read)
_ADDR_PRESENT_VOLTAGE = 62  # 1 byte, decivolts
_ADDR_PRESENT_TEMPERATURE = 63  # 1 byte, °C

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


class FeetechBus:
    """Real Feetech bus via ``scservo_sdk`` (``pip install feetech-servo-sdk``)."""

    def __init__(self, protocol_end: int = 0, name: str = "feetech-sts") -> None:
        self._protocol_end = protocol_end
        self._name = name
        self._port = None
        self._packet = None
        self._ids: list[int] = []

    def spec(self) -> DriverSpec:
        return DriverSpec(name=self._name, safety=_FEETECH_SAFETY)

    def open(self, port: str, baud: int, ids: list[int]) -> list[ServoInfo]:
        from scservo_sdk import PacketHandler, PortHandler  # lazy import

        self._port = PortHandler(port)
        self._packet = PacketHandler(self._protocol_end)
        if not self._port.openPort():
            raise RuntimeError(f"failed to open serial port {port}")
        if not self._port.setBaudRate(baud):
            raise RuntimeError(f"failed to set baud {baud} on {port}")
        self._ids = list(ids)
        # Ensure every joint is in POSITION mode before anything can be
        # commanded. Operating_Mode is EEPROM-adjacent, so torque must be off to
        # change it — which is also our safe default (nothing moves on connect).
        for sid in ids:
            try:
                self._packet.write1ByteTxRx(self._port, sid, _ADDR_TORQUE_ENABLE, 0)
                self._packet.write1ByteTxRx(self._port, sid, _ADDR_OPERATING_MODE, 0)
            except Exception:
                pass  # best-effort; ping below reports which servos are live
        return self.ping(ids)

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
            _model, comm, err = self._packet.ping(self._port, sid)
            if comm == COMM_SUCCESS and err == 0:
                found.append(ServoInfo(id=sid, model="STS" if self._protocol_end == 0 else "SCS"))
        return found

    def read_positions(self, ids: list[int]) -> list[ServoReading]:
        from scservo_sdk import COMM_SUCCESS

        out: list[ServoReading] = []
        for sid in (ids or self._ids):
            # One block read (position..temperature, addr 56-63) per servo
            # instead of four register round trips — each round trip can cost
            # up to ~16ms of USB-serial latency, and reads share the bus with
            # the mirror's target stream. The servo error byte is deliberately
            # NOT checked: it carries alarm flags (overload/overheat), and the
            # safety monitor must still see readings from a faulting servo.
            data, comm, _err = self._packet.readTxRx(self._port, sid, _ADDR_PRESENT_POSITION, 8)
            if comm != COMM_SUCCESS or len(data) < 8:
                continue
            out.append(
                ServoReading(
                    id=sid,
                    ticks=int(data[0] | (data[1] << 8)),
                    load=_signed_load(int(data[4] | (data[5] << 8))) / _LOAD_FULL_SCALE,
                    voltage=float(data[6]) / _VOLTAGE_SCALE,
                    temperature=int(data[7]),
                )
            )
        return out

    def write_positions(self, targets: dict[int, int]) -> None:
        from scservo_sdk import GroupSyncWrite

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
        group.txPacket()  # on a rare TX failure the next frame (≤40ms) corrects

    def set_torque(self, enable: bool, ids: list[int]) -> None:
        value = 1 if enable else 0
        for sid in (ids or self._ids):
            self._packet.write1ByteTxRx(self._port, sid, _ADDR_TORQUE_ENABLE, value)

    def set_torque_limit(self, fraction: float, ids: list[int]) -> None:
        # Conservative running torque cap (RAM register, resets on power cycle).
        clamped = max(0, min(1000, int(round(fraction * 1000))))
        for sid in (ids or self._ids):
            self._packet.write2ByteTxRx(self._port, sid, _ADDR_TORQUE_LIMIT, clamped)

    def set_acceleration(self, value: int, ids: list[int]) -> None:
        # Servo-level acceleration cap (lower = gentler ramps). Best-effort.
        clamped = max(0, min(254, int(value)))
        for sid in (ids or self._ids):
            try:
                self._packet.write1ByteTxRx(self._port, sid, _ADDR_ACCELERATION, clamped)
            except Exception:
                pass

    def read_homing_offsets(self, ids: list[int]) -> dict[int, int]:
        from scservo_sdk import COMM_SUCCESS

        out: dict[int, int] = {}
        for sid in (ids or self._ids):
            raw, comm, err = self._packet.read2ByteTxRx(self._port, sid, _ADDR_HOMING_OFFSET)
            if comm == COMM_SUCCESS and err == 0:
                out[sid] = _signed_offset(int(raw))
        return out

    def read_gains(self, ids: list[int]) -> dict[int, tuple[int, int, int]]:
        from scservo_sdk import COMM_SUCCESS

        out: dict[int, tuple[int, int, int]] = {}
        for sid in (ids or self._ids):
            vals: list[int] = []
            for addr in (_ADDR_POSITION_P_GAIN, _ADDR_POSITION_D_GAIN, _ADDR_POSITION_I_GAIN):
                v, comm, err = self._packet.read1ByteTxRx(self._port, sid, addr)
                if comm != COMM_SUCCESS or err != 0:
                    break
                vals.append(int(v))
            if len(vals) == 3:
                out[sid] = (vals[0], vals[1], vals[2])
        return out

    def write_gains(self, gains: dict[int, ServoGains]) -> None:
        # P/D/I live in the EEPROM area: unlock (Lock=0), write, re-lock. The
        # values PERSIST across power cycles — callers must log prior values.
        # Torque should be off (it is during connect, when this runs).
        for sid, g in gains.items():
            fields = (
                (_ADDR_POSITION_P_GAIN, g.p),
                (_ADDR_POSITION_D_GAIN, g.d),
                (_ADDR_POSITION_I_GAIN, g.i),
            )
            if g.is_empty():
                continue
            self._packet.write1ByteTxRx(self._port, sid, _ADDR_LOCK, 0)
            try:
                for addr, value in fields:
                    if value is not None:
                        clamped = max(0, min(254, int(value)))
                        self._packet.write1ByteTxRx(self._port, sid, addr, clamped)
            finally:
                self._packet.write1ByteTxRx(self._port, sid, _ADDR_LOCK, 1)

    def set_goal_speed(self, value: int, ids: list[int]) -> None:
        # Profile-velocity cap applied to every subsequent goal write (RAM).
        clamped = max(0, min(0xFFFF, int(value)))
        for sid in (ids or self._ids):
            try:
                self._packet.write2ByteTxRx(self._port, sid, _ADDR_GOAL_SPEED, clamped)
            except Exception:
                pass


def _signed_load(raw: int) -> int:
    """Feetech load is sign-magnitude in bit 10 of the 2-byte value."""
    magnitude = raw & 0x3FF
    return -magnitude if raw & 0x400 else magnitude


def _signed_offset(raw: int) -> int:
    """Feetech Homing_Offset is sign-magnitude in bit 11 of the 2-byte value."""
    magnitude = raw & 0x7FF
    return -magnitude if raw & 0x800 else magnitude
