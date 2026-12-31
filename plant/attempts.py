"""The simulated robot for controllers that need more time than the program, and the rules for scoring them.

The scorer's windows come from its own copy of the program, as in ``rig.g7``. A controller can move them in two
declared ways only, and with neither the run is bit-identical to ``G7Robot``:

* A phase that starts with "+" (feeling, looking, backing off) stops the scorer's program clock. Every window
  that has not begun moves later by the same time. The monitors (collision, drop, tip, loads) never stop.
* Phase "Grip" after a finished grip, before anything was lifted, starts a second attempt: a new set of windows,
  measured from the place where the article stood at the START of the run. The article is followed all the time from the
  first grip to the last: moving it more than 8 mm in between still fails "disturb", also when it is brought back. The audit
  of the force on the support goes on through all attempts.

A controller with the option feel may also find the time for it in its own program, by reaching faster, and grip when the program had planned it before it felt. The windows then go
back to there, never further, and it is one attempt without extra time.

These raise the event "schedule", and such a run is not delivered:

* a phase out of step with the plan, also a "Grip" before the program's own (apart from the case above),
* a "+" phase that belongs to no option of this run, and a further grip without the option retry. So with every option off no phase may wait and
  nothing is gripped twice. "+Think" belongs to the planner, when its program says how long it thought, and there the robot stands as the program begins,
* a "+" phase after a finished grip that no further grip follows. So nothing waits after the lift has begun, in the carry or after the release,
* a further grip after the lift has begun,
* a hand that is sent to close in a "+" phase, by force or by its opening, or by force in a phase of the program before the grip: a grasp that nobody
  counts. "+Clear" may close, but not on the article. NOT SEEN: closing by the opening alone in a phase of the program before the grip,
* an article lifted more than LIFTED in a "+" phase: it is carried there while the windows wait. After the first grip, and in every run that may
  look or try again (AGAIN), the same holds for a move of LIFTED in any direction,
* more extra time than ``allowance`` gives the option that uses it. An option that is off gets none, and none gets more than LIMIT, whatever
  its settings or the planner say. Time is never booked as negative.

That is not enough for the options retry, look and eye, whose runs are studies and never scores: score/verdict.py says why.

A brush is judged by the hardest press on the worktop between grip and release in EVERY phase, not only in "Wipe", in runs with an option of AGAIN.
Without one the old gate stands, as in the baseline. The record has the peaks by phase for all of them (``tool_N``).

Extra time is robot time: every second of it is simulated and watched, also the seconds in which a controller thinks. The record has
``attempts`` and ``extra_s``, so a scorer can show first-attempt and final success side by side; ``score`` also returns the
seconds by option (``extra``) and what they may be at most (``allowed``).
"""
import copy
from collections import Counter
from dataclasses import replace

import numpy as np

from control import chosen, core, eye, feel, gentle, look, retry
from rig import g7
from robot.home import Task

WINDOWS = ("grip", "take", "release", "share", "stop")
LIFTED = .02                    # m
AGAIN = "retry", "look", "eye"  # options that came after the lists p3d-*, whose runs must stay as they are
LIMIT = dict(think=150., clear=120., look=4., eye=5., feel=45., retry=60., edge=100., gentle=2., sight=14.)     # s that an option may add at most to any program
BRUSHES = "scrubber", "palmbrush"
OPTION = {"+Think": "think", "+Clear": "clear", "+Look": "look", "+feel": "feel", "+Probe": "feel", "+Back": "feel", "+Edge": "edge",
          "+feel edge": "edge", "+Halt": "gentle", "+Sight": "sight"}   # by the whole name or the first word of the
                                # phase, until the first grip. From then on every extra second is one of "retry"
STILL = 1e-6                    # rad or m that a goal may differ from the program's first one in "+Think"
GLIDE = .7                      # s, the largest correction from rest to rest (control.core, glide)
ASIDE = 10.                     # s for one hand to go beside a dish and come back, and to have looked for the place
AROUND = 10.                    # s more where it may go up, round the dish or farther out (Settings.far and over of control/feel.py). Hands 6 mm too high took 28.8 to 32.6 s in all for the
                                # old way there, and 28.55 s were allowed (int-study9, s9-dev01 and s9-other01)
LEAVE = 2.5 + 2 * GLIDE         # s to open, to drop the corrections and to move along the pad


def allowance(prog, options):
    """{option: most seconds it may add to this program}, from its own settings and the lengths of the segments it repeats."""
    def settings(part, name):
        value = options.get(name) or True
        return part.Settings() if value is True else part.Settings(**value)
    names = [s.name for s in prog.segments]
    grip = prog.segments[names.index("Grip")]
    enter, s, two = prog.segments[names.index("Grip") - 1], settings(feel, "feel"), len(grip.grip) > 1
    # One hand sinks from hover above the planned grasp to depth below the believed surface. Beside a dish it starts at the surface.
    down = s.hover + s.depth + (0. if two else float(np.clip(feel.clearance(prog, grip.grip, "Grip")[0], 0., s.near)))
    seconds = dict(feel=down / s.speed + down / s.away + GLIDE + (ASIDE + AROUND * (s.far or s.over)) * two, look=settings(look, "look").patience + GLIDE,
                   eye=settings(eye, "eye").patience + GLIDE)
    thought = getattr(prog, "notes", {}).get("think_s", 0.)         # what the planner itself says; the record shows it
    if options.get("clear") and hasattr(prog, "clear"):
        seconds["clear"] = prog.clear.duration
    r, way = settings(retry, "retry"), enter.t1 - enter.t0
    search = core.SETUP + core.CHECK * sum(retry.POSES) * len(r.along)
    again = grip.t1 - grip.t0 + way + search + seconds["feel"] * (not options.get("feel")) \
        + seconds["look"] * bool(options.get("look")) + seconds["eye"] * bool(options.get("eye"))
    seconds["retry"] = r.tries * again + (r.tries + 1) * (way + LEAVE)      # the last failure is left as well
    g = settings(gentle, "gentle")
    seconds["gentle"] = g.leave[0] / g.leave[1] + .3            # a hand that ran into something on the way in stops, goes back and ends the run
    if options.get("sight"):                                    # control/sight.py: up to four looks and the way of the hands after two of them. A study
        from control import sight
        seconds["sight"] = settings(sight, "sight").limit
    edge = getattr(prog, "notes", {}).get("edge")               # what the planner found worth measuring (control/edge.py)
    seconds = {**{k: v for k, v in seconds.items() if options.get(k)}, **({"think": thought} if thought else {}), **({"edge": edge["settings"]["limit"]} if edge else {})}
    return {k: min(v, LIMIT[k]) for k, v in seconds.items()}


class Robot(g7.G7Robot):
    def __init__(self, c, plan, options=None, camera=None, own=None, observers=(), **kw):
        options = {k: chosen(v, plan) for k, v in (options or {}).items()}
        self.allowed, self.used = allowance(plan, options), Counter()
        longer = copy.deepcopy(plan)
        longer.duration = plan.duration + sum(self.allowed.values())        # recorders and the time limit are sized from this
        self.start = plan.at(0.)[1:3]               # joint goals and place of the base as the program begins
        self.camera = camera                        # plant.camera.Camera, or None
        self.own = own                              # plant.frames.Own, or None
        super().__init__(c, longer, observers=(self._watch, *observers), **kw)
        if own:
            own.begin(self)
        self.plan.duration = self.task.stop = plan.duration
        self.extra = 0.
        self.attempts = 1
        self.grip = self.task.grip, self.task.take
        self.gripped = self.let_go = self.went_on = False   # the first grip began; it was left in a "+" phase; the program went on after a grip
        self.strict = any(options.get(k) for k in AGAIN)
        self.stood = None                           # where the article was when the windows began to wait
        self.moved = 0.                             # m from its first place, the most since the first grip
        self.tool = Counter()                       # N, hardest press of a brush by phase
        self.look_eye = "eye" if options.get("eye") else "look"

    def step(self, command):
        t = round(self.i * self.dt, 7)
        phase, waits = command.phase, command.phase[:1] == "+"
        squeezes = any(g.force_N is not None for g in command.jaw.values())
        if waits:
            tick = self.count * self.dt
            self.extra += tick
            option = OPTION.get(phase) or OPTION.get(phase.split()[0])
            self._charge(t, "retry" if self.gripped else self.look_eye if option == "look" else option, tick)
            if option == "think":
                goals, x = self.start
                if max(abs(command.base[0] - x), abs(command.base[1]), *(np.abs(command.q[k] - g).max() for k, g in zip("ab", goals))) > STILL:
                    self._late(t)
            for name in WINDOWS:
                value = getattr(self.task, name)
                if value is not None and value > t - 1e-6:
                    setattr(self.task, name, value + tick)
            clears = phase.split()[0] == "+Clear" and not self.gripped
            if self.went_on or not clears and (squeezes or min(g.open_m for g in command.jaw.values()) < self.plan.gap - .001):
                self._late(t)
            self.let_go |= self.gripped
            if self.stood is None:
                self.stood = self.task.item.xpos.copy()
        elif self.state == "enabled":
            self.stood = None
            if phase == "Grip" and not self.gripped:
                self._in_time(t)
            planned = self.plan.phase(round(t - self.extra, 7))
            if self.gripped and phase == "Grip" != planned:
                self._again(t)
            elif phase != planned or self.let_go or squeezes and not self.gripped and phase != "Grip":
                self._late(t)
            self.gripped |= phase == "Grip" == planned  # one before its time is no grip: the windows would move forward and leave time to spend
            self.went_on |= self.gripped and phase != "Grip"
        reading = super().step(command)
        here = self.task.item.xpos
        if self.gripped and not self.went_on:
            self.moved = max(self.moved, float(np.linalg.norm(here - self.task.origin)))
        if waits and (here[2] - self.task.origin[2] > LIFTED or (self.gripped or self.strict) and np.linalg.norm(here - self.stood) > LIFTED):
            self._late(t)
        return self.own.after(self, command, reading) if self.own else reading

    def _watch(self, robot, t, phase, closed, pairs):
        """Observer: runs right after the scorer has sampled, while the contacts are still those of ``pairs``."""
        if phase[:1] == "+" and closed and any(a in self.mon.pad and b in self.task.handle for a, b in pairs):
            self._late(t)                           # "+Clear" closes on the canister, never on the article
        if self.task.k in BRUSHES and self.gripped and t < self.task.release - 1e-6:
            load = float(self.task.contacts(pairs)[1])
            if load > 0.:
                self.tool[phase] = max(self.tool[phase], load)

    def _in_time(self, t):
        """The first grip comes before the windows expect it. As far as "+feel" made them wait they go back to it. The time of every other option stays."""
        late = t - self.grip[0]
        back = self.extra - late
        if "feel" in self.allowed and 1e-6 < back <= self.used["feel"] + 1e-6:
            for name in WINDOWS:
                value = getattr(self.task, name)
                if value is not None:
                    setattr(self.task, name, value - back)
            self.used["feel"] = max(self.used["feel"] - back, 0.)
            self.extra = late

    def _late(self, t):
        self.mon.t, self.mon.delta = t, self.count * self.dt
        self.mon.flag("schedule", True)

    def _charge(self, t, option, seconds):
        """An option that is off is in no ``allowed``: not even a moment, or a time less than nothing, is its own."""
        option = option or "none"
        self.used[option] += max(seconds, 0.)
        if option not in self.allowed or seconds < -1e-6 or self.used[option] > self.allowed[option] + 1e-6:
            self._late(t)

    def _again(self, t):
        old = self.task
        if old.lift > LIFTED or self.went_on:
            self._late(t)                           # it was carried: a new attempt would hide a drop
        self.let_go = False
        task = Task(self.mon, old.d, self.plan)
        late = t - self.grip[0]
        for name in WINDOWS:
            value = getattr(task, name)
            if value is not None:
                setattr(task, name, value + late)
        self._charge(t, "retry", late - self.extra)     # the failed grip itself
        self.extra = late
        task.offset, task.origin, task.goal = old.offset, old.origin, old.goal
        task.max_pre = max(old.max_pre, self.moved, float(np.linalg.norm(old.item.xpos - old.origin)))
        task.tilt, task.trace, task.audit = old.tilt, old.trace, old.audit
        self.task = task
        self.attempts += 1

    def _read(self):
        reading = super()._read()
        return replace(reading, look=self.camera.frame(self, reading)) if self.camera else reading

    def score(self):
        if self.strict and self.tool:
            self.task.peak = max(self.task.peak, *self.tool.values())
        row = super().score()
        row["metrics"].update(attempts=self.attempts, extra_s=self.extra, extra=dict(self.used), allowed=self.allowed, tool_N=dict(self.tool))
        return row
