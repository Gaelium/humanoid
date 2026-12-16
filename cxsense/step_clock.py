"""Exact schedule checks for a timestep refinement of the public plate pilot."""
from dataclasses import dataclass

from robot import bus_time, wrist_drive

GRIDS_NS = (250_000, 125_000, 62_500)
T0_MS, END_MS = 13_500, 15_200


def cadence(step_ns):
    """Reject any grid that moves a packet or the jaw and outer loops."""
    if type(step_ns) is not int or step_ns <= 0:
        raise ValueError("Use a positive integer nanosecond timestep")
    dt = step_ns*1.e-9
    bus = bus_time.plan("three", dt)
    clock = wrist_drive.Clock(period=.005, feedback="counts", wire="three")
    wrist = clock.ticks(dt, 200)
    jaw = bus_time.ticks(1000, dt)
    if (step_ns*jaw != 1_000_000 or step_ns*wrist != 5_000_000 or 250_000 % step_ns or
            bus.slot != 250 or bus.apply != 2000 or bus.jaw("a") != (0, 750) or bus.jaw("b") != (250, 750)):
        raise ValueError("Off-grid timing")
    return dict(step_ns=step_ns, outer=wrist, jaw=jaw, slot=bus_time.ticks(bus.slot, dt),
                apply=bus_time.ticks(bus.apply, dt), readers={k: bus_time.ticks(bus.jaw(k)[0], dt) for k in "ab"},
                jaw_apply=bus_time.ticks(750, dt))


@dataclass(frozen=True)
class Grid:
    ns: int

    def __post_init__(self):
        cadence(self.ns)
        if self.ns not in GRIDS_NS:
            raise ValueError("Unregistered refinement grid")

    @property
    def dt(self):
        return self.ns/1_000_000_000

    @property
    def stride(self):
        return 5_000_000//self.ns

    @property
    def factor(self):
        return GRIDS_NS[0]//self.ns

    def index(self, ms):
        steps, remainder = divmod(ms*1_000_000, self.ns)
        if type(ms) is not int or ms < 0 or remainder:
            raise ValueError("Expected a nonnegative integral millisecond time")
        return steps

    @property
    def grip(self):
        return self.index(T0_MS)

    @property
    def end(self):
        return self.index(END_MS)

    def buses(self, wrist, readers):
        """Check observed serial counters and timing after the last pre-lift sample."""
        if (wrist["schedule"] != "three" or wrist["slot_us"] != 250 or wrist["apply_us"] != 2000
                or wrist["reads"] != self.end//self.stride*12 or wrist["order"] != ["yaw", "pitch", "roll"]):
            raise ValueError("Unexpected wrist polling")
        if set(readers) != set("ab"):
            raise ValueError("Expected both hands")
        for tag, source in readers.items():
            note = source.out["bus"]
            if (note["read_us"] != {"a": 0, "b": 250}[tag] or note["apply_us"] != 750 or
                    note["writes"] != END_MS or note["reads"] != END_MS or source.tick != self.end):
                raise ValueError("Unexpected series actuator polling")
