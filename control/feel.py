"""Feel for the supporting surface with the fingertips before the grasp, and set the hand height from it.

The open hand stops a few millimetres above the planned grasp, sinks slowly in phase "+feel", stops on a rise in force,
backs off to a chosen tip clearance in phase "+Back off" before the jaws close, and keeps that height correction to the
end of the run. No other phase is called "+feel" and none may touch. The force comes from

  source "axial"  the load cell of the hand along its approach axis (Reading.wrist_N)
  source "load"   the joints that report load, solved for a force on the tips with the forward kinematics.
                  The AM-ARM200 has only this.

The zero is taken while the hand already sinks, so friction has the same sign in the zero and in the touch.
"""
from dataclasses import dataclass

import numpy as np

from .core import Part

# Outline of one finger from the TCP: along the approach axis, beyond the face, half width, m (robot.short_end).
TIP = ((.029, 0., .032), (.029, .004, .032), (.015, .016, .052))
FACE = .0336                    # TCP to the front of the jaw carrier, m
AWAY = .02                      # m/s, retreat from a touch


@dataclass(frozen=True)
class Settings:
    source: str = "axial"
    gap: float = .0006          # m, tip clearance kept after the touch
    hover: float = .0085        # m above the planned grasp where the search starts
    depth: float = .0085        # m below the believed surface where it gives up
    speed: float = .002         # m/s
    least: float = 1.           # N, smallest rise that counts as a touch
    sigmas: float = 6.          # and in units of the noise seen while taring
    count: int = 2              # fresh readings in a row
    tare: tuple = (.10, .32)    # s after the start of the descent
    give: float = 0.            # N/mm of a hand with sprung tips, 0 for a rigid one
    near: float = .015          # m, tips planned higher than this do not need the surface


class Force:
    """Vertical force on the tips of one hand, up positive, N."""

    def __init__(self, source, spec, kin, tag):
        self.source, self.joints, self.kin, self.tag = source, spec.arms[tag], kin[tag], tag
        self.weights = None
        dx, dz, *_ = spec.notes.get("finger", (0., TIP[0][0]))  # tip edge from the TCP: along closing, along approach
        self.tip = np.array([dz, dx, 0.])
        if source == "axial" and not spec.wrist_force:
            raise ValueError(f"{spec.name} has no wrist cell: use source='load'")

    def aim(self, q):
        """Weights that turn load fractions into the upward part of a force on the tips at posture q. The other two
        parts are solved for as well: friction on the surface loads the wrist more than the touch does. Returns the
        newtons of noise for one unit of load noise."""
        def tip(q):
            p, R = self.kin.fk(q)
            return p + R @ self.tip
        w = np.zeros((len(self.joints), 3))         # load fractions for 1 N along x, y and z
        for i, j in enumerate(self.joints):
            if j.reports_load:
                h = 1e-4 * np.eye(len(self.joints))[i]
                w[i] = -(tip(q + h) - tip(q - h)) / 2e-4 / j.effort
        self.weights = np.linalg.pinv(w, rcond=.1)[2]
        return float(np.linalg.norm(self.weights))

    def __call__(self, reading):
        if self.source == "axial":
            down = -self.kin.fk(reading.q[self.tag])[1][2, 0]
            return reading.wrist_N[self.tag] / max(down, .3)
        return float(self.weights @ np.nan_to_num(reading.load[self.tag]))


def lowest(R, gap=0.):
    """How far the lowest fingertip point is below the TCP for a hand with axes R and this jaw opening."""
    return -min(R[2] @ (x, a * (.5 * gap + y), b * z) for x, y, z in TIP for a in (-1, 1) for b in (-1, 1))


class Low(Part):
    """What the parts for picks near the surface share: the planned tip clearance and whether the hand may touch."""

    def __init__(self, ctl, near=.015):
        super().__init__(ctl)
        self.tag = ctl.arms[0]
        d = ctl.prog.c["room"]
        self.clear, R = self.above("Grip")          # planned tip clearance over the believed surface
        self.why = "two hands" if len(ctl.arms) > 1 else "the hand does not point down" if R[2, 0] >= -.85 else \
            "the tips stay well above the surface" if self.clear >= near else \
            "the article reaches the jaw carrier" if d["dims"][2] >= lowest(R) + FACE - .005 else None
        self.on = self.why is None

    def above(self, name):
        """Planned tip clearance where segment ``name`` begins, and the hand axes there."""
        prog = self.ctl.prog
        p, R = self.ctl.kin[self.tag].fk(prog.at(next(s.t0 for s in prog.segments if s.name == name))[1]["ab".index(self.tag)])
        return float(p[2] - lowest(R, prog.gap) - prog.c["room"]["z"]), R


class Press(Low):
    """Sprung tips without feeling: go a fixed distance lower than planned, so that errors up and down fit the travel."""

    def __init__(self, ctl, down):
        super().__init__(ctl, near=.002)
        self.down = down
        ctl.log["press"] = dict(on=self.on, why=self.why)

    def during(self, name, u):
        if self.on and name == "Enter":
            self.ctl.trim[self.tag][2] = -self.down * u ** 3 * (10 - 15 * u + 6 * u * u)


class Feel(Low):
    def __init__(self, ctl, settings=Settings(), first=1):
        super().__init__(ctl, settings.near)
        self.s = settings
        self.first = first          # attempt from which on the hand feels
        prog, d = ctl.prog, ctl.prog.c["room"]
        # Under a wall unit the hand comes down in front of the article and slides in: it has to feel before the slide.
        names = [x.name for x in prog.segments]
        self.at = "Enter" if self.on and self.above("Enter")[0] < settings.near else "Grip"
        self.ramp = prog.segments[names.index(self.at) - 1]     # the hand rises to the hover height during this one
        self.now, self.z = None, 0.
        self.probe = None
        if len(ctl.arms) == 2 and d["item"] in ("plate", "bowl"):
            from .probe import find
            self.probe = getattr(prog, "probe", None) or find(prog, settings.hover)
            self.why = None if self.probe else "no checked place beside the dish"
        ctl.log["feel"] = dict(on=self.on or self.probe is not None, why=self.why, first=first, clear_mm=1e3 * self.clear)

    def beside(self):
        """Touch the bare surface with one hand, then move both hands by what it found."""
        ctl, s, tag, log = self.ctl, self.s, self.probe["tag"], self.ctl.log["feel"]
        start = ctl.plain.q[tag]
        yield from ctl.swing("Probe", tag, self.probe["over"])
        yield from ctl.swing("Probe", tag, self.probe["above"])
        found = yield from touch(ctl, tag, s, 0., -s.hover - s.depth, log)
        yield from ctl.glide("Back off", {tag: np.zeros(4)}, AWAY)
        yield from ctl.swing("Probe", tag, self.probe["over"])
        yield from ctl.swing("Probe", tag, start)
        z = 0. if found is None else found + s.hover
        log.update(probe=tag, touch_mm=None if found is None else 1e3 * z, trim_mm=1e3 * z)
        yield from ctl.glide("Probe", {k: np.array([0., 0., z, 0.]) for k in ctl.arms})

    def during(self, name, u):
        if self.on and self.now is self.ramp:
            self.ctl.trim[self.tag][2] = self.z + (self.s.hover - self.z) * u ** 3 * (10 - 15 * u + 6 * u * u)

    def before(self, name):
        if self.ctl.attempt < self.first:
            return
        if self.probe and name == "Enter":
            yield from self.beside()
        self.now, trim = self.ctl.segment(), self.ctl.trim[self.tag]
        self.z = float(trim[2])
        if self.on and name == self.at:
            if self.z < self.s.hover - 1e-4:        # a second attempt starts from here
                yield from self.ctl.glide("Probe", {self.tag: np.array([*trim[:2], self.s.hover, trim[3]])})
            end = -self.s.depth - max(0., self.clear)
            found = yield from touch(self.ctl, self.tag, self.s, self.s.hover, end, self.ctl.log["feel"])
            z = 0. if found is None else found + max(self.s.gap, self.clear if self.clear > .002 else self.s.gap)
            yield from settle(self.ctl, self.tag, z, self.ctl.log["feel"])


def touch(ctl, tag, s, z, end, log):
    """Sink from trim z to trim end until the tips meet something. Returns the trim at the touch, or None."""
    force = Force(s.source, ctl.spec, ctl.kin, tag)
    if s.source == "load":
        log["N_per_load"] = force.aim(np.array(ctl.plain.q[tag], dtype=float))
    planned = ctl.height(tag, ctl.plain.q[tag])
    dt, tare, hits, t = ctl.step_s, [], 0, 0.
    zero = limit = None
    top = 0.
    while z > end:
        t += dt
        z -= s.speed * min(1., t / .08) * dt
        ctl.trim[tag][2] = z
        yield ctl.wait("feel")
        if not ctl.reading.fresh:
            continue
        f = force(ctl.reading)
        if t < s.tare[0]:
            continue
        if t < s.tare[1]:
            tare.append(f)
            continue
        if zero is None:
            zero = float(np.mean(tare))
            limit = max(s.least, s.sigmas * float(np.std(tare)))
        top = max(top, f - zero)
        hits = hits + 1 if f - zero > limit else 0
        if hits >= s.count:
            at = ctl.height(tag, ctl.reading.q[tag]) - planned
            if s.give:
                at += (f - zero) / s.give * 1e-3
            log.update(touch_mm=1e3 * at, felt_N=top, limit_N=limit, feel_s=t)
            return at
    log.update(touch_mm=None, felt_N=top, limit_N=limit, feel_s=t)
    return None


def settle(ctl, tag, z, log, seconds=.30):
    """Move to trim z without delay and take out the standing difference between command and encoder."""
    n, step = round(seconds / ctl.step_s), AWAY * ctl.step_s
    planned, rest = ctl.height(tag, ctl.plain.q[tag]), []
    while n:
        left = z - ctl.trim[tag][2]
        ctl.trim[tag][2] += float(np.clip(left, -step, step))
        n -= abs(left) <= step
        yield ctl.wait("Back off")
        if n < 12 and ctl.reading.fresh:
            rest.append(ctl.height(tag, ctl.reading.q[tag]) - planned)
    error = float(np.clip(z - np.mean(rest), -.0006, .0006)) if rest else 0.
    ctl.trim[tag][2] = z + error
    log.update(trim_mm=1e3 * ctl.trim[tag][2], standing_mm=-1e3 * error)
