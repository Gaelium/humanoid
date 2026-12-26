"""Stop when the readings show a load that the program does not expect in this phase. An option of control.make, off by default.

It stands around the finished controller and changes no command until it stops. Then the joints stay where they were measured, the wheels stand, and the jaws keep their last command
and so what they hold. Joints that the push holds back go back by as much, a few millimetres, and give way if something still presses once the arm is calm. After ``rest`` seconds it
ends the run with rig.api.Stopped("overload", which joint, how far, in which phase). Such a run is a failure and stays one: nothing here tries again.

Four readings, each against the most that good runs show in phases of the same kind (MOST), times ``spare``:

  lag     how far a joint is from every goal of the last ``follow`` seconds. A position drive pushes in proportion to it, so this speaks for the joints that report no load: lift,
          shoulder and elbow of the home robot. arm/robot.py does the same with each servo of the AM-ARM200 (Limits.behind, _weigh) and says "overload" too
  load    what the joints of the wrist report
  cell    the load cell in the hand, along its approach axis, without the weight of the hand itself
  turn    how far the wheels say that the robot has turned: no program turns it, so something pushed it round. A folded arm that meets something while the robot drives shows nowhere else

What it cannot do. It feels a push only as far as that moves a joint away from its goal, so it comes after the first blow. It says which joint is held back, not what was hit. A drive
too weak for its program stops the run as well. The way that the robot drives and the opening of the jaws are not watched. And after a stop the drive of the wheels still turns the
robot back to where it was, because no command lets go of that.

Seconds count, never readings: a limit has to be passed for ``hold`` s without a break, in at least two fresh readings.
"""
from dataclasses import dataclass, replace

import numpy as np

from rig import api

# What a phase may bring. "air": the hands are empty and touch nothing. "hold": something is held, clear of everything, or a fingertip feels for the table. "touch", also for every name
# that is not here: a hand works on something, as in Grip, Pull, Place, Land, Release, Press, Wipe, Receive, Share, Yield. "swing": as "hold", but one arm goes out to the side and back.
KIND = {**dict.fromkeys(("+Think", "+Probe", "+Look", "Stand by", "Approach", "Advance", "Park", "Tuck", "Reach", "Enter", "Descend", "Clear", "Withdraw", "Settle"), "air"),
        **dict.fromkeys(("+feel", "+Back", "+Halt", "Lift", "Transfer", "Carry", "Lower", "Show", "Present", "Ready", "Separate", "Tare"), "hold"), "+Edge": "swing"}
# m or rad, shares of full scale, N, rad. The most in the delivered runs of 15 development requests, one of each task, simulated, each without errors, as firstbuild, firstbuild-high and
# rough: python -m plant.guard most p3g-honest01. 0.0004 m in the lift is what the encoder and the play leave; the wrist yields by 0.045 when a door is pulled. No kind is stricter than
# the one before it. Another robot needs a table of its own, from its own good runs.
MOST = dict(
    air=dict(lag=dict(lift=.0004, shoulder=.0090, elbow=.0089, wrist_yaw=.0106, wrist_pitch=.0123, wrist_roll=.0111), load=dict(wrist_yaw=.27, wrist_pitch=.32, wrist_roll=.23), cell=2.9, turn=.0016),
    hold=dict(lag=dict(lift=.0006, shoulder=.0155, elbow=.0114, wrist_yaw=.0115, wrist_pitch=.0164, wrist_roll=.0111), load=dict(wrist_yaw=.33, wrist_pitch=.32, wrist_roll=.23), cell=5.7, turn=.0016),
    # The base turned by 4 mrad when the arm swung over to the edge of a worktop, touching nothing (known shelf 99, three of three delivered runs of p3h-fit01), and by 9.6 mrad in
    # p3h-unseen01 (homesfour 245, both runs; they were lost later, at the grip).
    swing=dict(lag=dict(lift=.0006, shoulder=.0155, elbow=.0114, wrist_yaw=.0115, wrist_pitch=.0164, wrist_roll=.0111), load=dict(wrist_yaw=.33, wrist_pitch=.32, wrist_roll=.23), cell=5.7, turn=.0096),
    touch=dict(lag=dict(lift=.0022, shoulder=.0155, elbow=.0131, wrist_yaw=.0455, wrist_pitch=.0321, wrist_roll=.0111), load=dict(wrist_yaw=1.02, wrist_pitch=.84, wrist_roll=.23), cell=23.3, turn=.0153))


@dataclass(frozen=True)
class Settings:
    spare: float = 2.       # a limit is so many times the most that good runs showed
    follow: float = .10     # s that a joint may be late, beside the age of the reading
    hold: float = .04       # s that a limit must be passed
    rest: float = 1.        # s that the robot stands still before the run ends
    watch: bool = False     # write down when it would have stopped, and why, and touch nothing: the run is the same as without the guard
    calm: float = .25       # s after the stop until the arm has stopped swinging. From then on a joint that is still pushed gives way
    back: float = 1.        # a joint that was held back goes so many times as far back as it stops: robot and arm are bent by the push as the drive is


def kind(phase):
    return KIND.get(phase, KIND.get(phase.split(" ")[0] if phase[:1] == "+" else phase, "touch"))


class Guard:
    """The rule alone: ``sent`` for every command, ``check`` for every reading. It changes nothing."""

    def __init__(self, spec, kin, settings=Settings()):
        self.spec, self.kin, self.s = spec, kin, settings
        self.roles = [(tag, k, j) for tag, joints in spec.arms.items() for k, j in enumerate(joints)]
        strange = sorted({j.role for _, _, j in self.roles} - set(MOST["air"]["lag"]))
        self.why = f"no limits are known for joints of the kind {', '.join(strange)}" if strange else None
        table = lambda what: {name: settings.spare * np.array([most[what].get(j.role, np.inf) for _, _, j in self.roles]) for name, most in MOST.items()}
        self.lag, self.load = table("lag"), table("load")
        self.cell, self.turn = ({name: settings.spare * most[what] for name, most in MOST.items()} for what in ("cell", "turn"))
        self.near = 0.              # the nearest that any reading came to its limit, 1 is at it
        self.goals = []             # (time, goal of every joint)
        self.phase = ""
        self.weight = {}            # N of each hand on its own cell
        self.tare = {tag: [] for tag in spec.arms} if spec.wrist_force else {}
        self.over = {}              # what is beyond its limit -> (since when, readings)

    def sent(self, t, command):
        self.goals.append((t, np.concatenate([command.q[tag] for tag in self.spec.arms])))
        self.phase = command.phase

    def heavy(self, r):
        """N on each cell without the weight of its hand, which it learns while the robot still stands: {tag: N}"""
        out = {}
        for tag, seen in self.tare.items():
            if r.wrist_N[tag] is None or not np.isfinite(r.wrist_N[tag]):   # a cell that says nothing pushes nowhere. The other three still speak
                continue
            down = -self.kin[tag].fk(r.q[tag])[1][2, 0]
            if tag in self.weight:
                out[tag] = r.wrist_N[tag] + self.weight[tag] * down
            elif r.t < .1:                      # the filter of the cell has not settled
                continue
            elif r.t < .25:
                seen.append((r.wrist_N[tag], down))
            elif seen and min(d for _, d in seen) > .5:
                self.weight[tag] = -float(np.median([w / d for w, d in seen]))
        return out

    def measure(self, r):
        """-> (how far each joint is past the highest of its goals, below zero under the lowest; size of each load; {tag: N on the cell}; rad that the robot has turned)"""
        while len(self.goals) > 1 and self.goals[1][0] <= r.t - r.age - self.s.follow:
            self.goals.pop(0)
        goals = np.array([g for _, g in self.goals])
        q, load = (np.concatenate([x[tag] for tag in self.spec.arms]) for x in (r.q, r.load))
        return np.maximum(q - goals.max(0), 0.) - np.maximum(goals.min(0) - q, 0.), np.nan_to_num(np.abs(load)), self.heavy(r), abs(r.base[1]) if r.base else 0.

    def check(self, r):
        """-> None, or what is wrong in plain words"""
        if self.why or not r.fresh or not self.goals:
            return None
        (lag, load, cells, turn), name, found = self.measure(r), kind(self.phase), {}
        behind = np.abs(lag)
        self.near = max(self.near, float((behind / self.lag[name]).max()), float((load / self.load[name]).max()), turn / self.turn[name], *(abs(n) / self.cell[name] for n in cells.values()))
        for k in np.flatnonzero(behind > self.lag[name]):
            tag, _, j = self.roles[k]
            found["lag", k] = f"the {j.role.replace('_', ' ')} of arm {tag} stays {1e3 * behind[k]:.{1 if j.unit == 'm' else 0}f} m{j.unit} behind its goal in {self.phase}, good runs at most {1e3 * self.lag[name][k] / self.s.spare:.1f}"
        for k in np.flatnonzero(load > self.load[name]):
            tag, _, j = self.roles[k]
            found["load", k] = f"the {j.role.replace('_', ' ')} of arm {tag} reports a load of {load[k]:.2f} in {self.phase}, good runs at most {self.load[name][k] / self.s.spare:.2f}"
        for tag, n in cells.items():
            if abs(n) > self.cell[name]:
                found["cell", tag] = f"something pushes on hand {tag} with {n:+.0f} N in {self.phase}, good runs show at most {self.cell[name] / self.s.spare:.0f} N"
        if turn > self.turn[name]:
            found["turn", 0] = f"the robot was turned by {1e3 * turn:.0f} mrad in {self.phase}, good runs show at most {1e3 * self.turn[name] / self.s.spare:.1f}"
        self.over = {k: (self.over.get(k, (r.t, 0))[0], self.over.get(k, (r.t, 0))[1] + 1) for k in found}
        return next((found[k] for k, (since, n) in self.over.items() if n > 1 and r.t - since >= self.s.hold - 1e-9), None)


class Guarded:
    """A controller with the guard around it."""

    def __init__(self, ctl, spec, kin, settings=Settings()):
        self.ctl, self.spec, self.guard = ctl, spec, Guard(spec, kin, settings)
        self.note = dict(on=self.guard.why is None, **({"watch": True} if settings.watch else {}), **({"why": self.guard.why} if self.guard.why else {}))
        self.last = self.held = self.most = None    # the last command; (since when, why, the command that holds the robot); the lag that good runs show in the phase of the stop

    @property
    def log(self):
        return {**(getattr(self.ctl, "log", None) or {}), "guard": dict(self.note, near=round(self.guard.near, 3))}

    def step(self, reading):
        why = None if self.held else self.guard.check(reading)
        if why and self.guard.s.watch:              # the first time in each phase that it would have stopped the run. The very first is the one that counts
            seen = self.note.setdefault("would", [])
            if not any(x["phase"] == self.guard.phase for x in seen) and len(seen) < 20:
                seen.append(dict(t=round(reading.t, 4), phase=self.guard.phase, kind=kind(self.guard.phase), why=why))
            why = None
        if why:
            t, base = reading.t, self.last.base
            self.most = self.guard.lag[kind(self.guard.phase)] / self.guard.s.spare
            goal = {tag: np.array(reading.q[tag], float) for tag in self.spec.arms}
            for tag, k, lag in self.pushed(reading):
                j = self.spec.arms[tag][k]
                goal[tag][k] = np.clip(goal[tag][k] + self.guard.s.back * lag, j.lower, j.upper)
            self.held = t, why, replace(self.last, q=goal, base=base and (reading.base[0] if reading.base else base[0], 0.))
            self.note.update(stopped=why, t=round(t, 4))
        if self.held and reading.t - self.held[0] >= self.guard.s.rest:
            raise api.Stopped("overload", self.held[1])
        try:
            c = self.ctl.step(reading)
        except Exception:
            if not self.held:
                raise
            c = None
        if self.held:                               # the program goes on for its clock and the names of its phases alone, so that the record stays in step
            if c is None:
                raise api.Stopped("overload", self.held[1])
            if reading.fresh and reading.t - self.held[0] > self.guard.s.calm:      # what the push had bent springs back and may press once more: 82 N for 0.9 s on a counter
                for tag, k, _ in self.pushed(reading):
                    self.held[2].q[tag][k] = reading.q[tag][k]
            c = replace(self.held[2], t=c.t, phase=c.phase, q={tag: q.copy() for tag, q in self.held[2].q.items()})
        if c is not None:
            self.guard.sent(reading.t, c)
            self.last = c
        return c

    def pushed(self, reading):
        """[(tag, joint, m or rad)] of the joints that are further from their goals than good runs ever show"""
        lag, *_ = self.guard.measure(reading)
        return [(tag, k, lag[n]) for n, (tag, k, _) in enumerate(self.guard.roles) if abs(lag[n]) > self.most[n]]
