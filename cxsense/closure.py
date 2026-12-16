"""Local series-drive slew experiment. Controller inputs are delayed commands and sensors only."""
from collections import deque
from dataclasses import replace
from math import isfinite, sqrt

NATIVE = .015
RATES = {"native": NATIVE, "slow9": .009, "slow6": .006, "staged": NATIVE}
WINDOW = 340
DELAY = 4


def threshold(diameter):
    """Estimated total gap at transition. Units are metres."""
    r = diameter/2. - .008
    if not isfinite(r) or r <= .032:
        raise ValueError("Plate too small for the assumed grip")
    return .008 + r - sqrt(r*r - .032**2) + .004


class Profile:
    """One hand. One tick per 5 ms of the local motor regulator."""
    def __init__(self, mode, diameter):
        self.mode = mode
        self.fast = RATES[mode]
        self.gap_limit = threshold(diameter)
        self.queue = deque(maxlen=DELAY+1)
        self.active = 0
        self.trigger = None

    def tick(self, closing, gap, touch):
        self.queue.append((gap, bool(touch)))
        if not closing:
            self.active = 0
            self.trigger = None
            return NATIVE
        self.active += 1
        if self.active > WINDOW:
            return NATIVE
        if self.mode != "staged":
            return self.fast
        if self.trigger is None and len(self.queue) > DELAY:
            old_gap, old_touch = self.queue[0]
            if old_touch or old_gap <= self.gap_limit:
                self.trigger = dict(tick=self.active-1, gap_mm=old_gap*1000., touch=old_touch)
        return .0045 if self.trigger is not None else self.fast


def effort(pair):
    """Return the requested closing effort or zero for aperture feedback."""
    a, b = pair
    if a is None and b is None:
        return 0.
    if a is None or a != b or not isfinite(a) or a >= 0.:
        raise ValueError("Unexpected asymmetric or nonclosing command")
    return -float(a)


class Scheduled:
    """Permit one speed change per local tick. Never receives the physical task."""
    def __init__(self, mode, diameter, readers):
        self.readers = readers
        self.profiles = [Profile(mode, diameter) for _ in readers]
        self.modes = []
        for reader in readers:
            spec = reader.loop.s
            if (spec.speed, spec.touch, spec.opening, spec.scale_um) != (NATIVE, .0045, .021, 100):
                raise ValueError("Unexpected native series settings")
            self.modes.append({v: spec if v == NATIVE else replace(spec, speed=v)
                               for v in {*RATES.values(), .0045}})
        self.command = [0., 0.]
        self.changes = {}

    def tick(self, tick, forces, gaps, contacts):
        if len(gaps) != 4 or len(forces) != 4 or len(contacts) != 2 or len(self.readers) != 2:
            raise ValueError("Expected two instrumented hands")
        for i, tag in enumerate("ab"):
            j = 2*i
            self.command[i] = effort(forces[j:j+2])
            profile = self.profiles[i]
            speed = profile.tick(self.command[i] > 0., float(gaps[j]+gaps[j+1]), contacts[i])
            if profile.trigger is not None:
                self.changes.setdefault(tag, dict(profile.trigger, time_s=.005*tick))
            loop = self.readers[i].loop
            if loop.s.speed != speed:
                loop.s = self.modes[i][speed]
