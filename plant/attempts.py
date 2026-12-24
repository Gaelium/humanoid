"""The simulated robot for controllers that need more time than the program, and the rules for scoring them.

The scorer's windows come from its own copy of the program, as in ``rig.g7``. A controller can move them in two
declared ways only, and with neither the run is bit-identical to ``G7Robot``:

* A phase that starts with "+" (feeling, looking, backing off) stops the scorer's program clock. Every window
  that has not begun moves later by the same time. The monitors (collision, drop, tip, loads) never stop.
* Phase "Grip" after a finished grip, before anything was lifted, starts a second attempt: a new set of windows,
  measured from the place where the article stood at the START of the run. Moving it more than 8 mm in a failed
  attempt still fails "disturb".

These raise the event "schedule", and such a run is not delivered:

* a phase out of step with the plan,
* an article lifted more than LIFTED in a "+" phase: it is carried there while the windows wait,
* more extra time than ``allowance`` gives the option that uses it. An option that is off gets none.

Extra time is robot time: every second of it is simulated and watched, also the seconds in which a controller thinks. The record has
``attempts`` and ``extra_s``, so a scorer can show first-attempt and final success side by side; ``score`` also returns the
seconds by option (``extra``) and what they may be at most (``allowed``).
"""
import copy
from collections import Counter
from dataclasses import replace

import numpy as np

from control import core, feel, look, retry
from rig import g7
from robot.home import Task

WINDOWS = ("grip", "take", "release", "share", "stop")
LIFTED = .02                    # m
OPTION = {"+Think": "think", "+Clear": "clear", "+Look": "look", "+feel": "feel", "+Probe": "feel", "+Back": "feel",
          "+Edge": "edge", "+feel edge": "edge"}    # by the whole name or the first word of the
                                # phase, until the first grip. From then on every extra second is one of "retry"
GLIDE = .7                      # s, the largest correction from rest to rest (control.core, glide)
ASIDE = 10.                     # s for one hand to go beside a dish and come back, and to have looked for the place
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
    seconds = dict(feel=down / s.speed + down / s.away + GLIDE + ASIDE * two, look=settings(look, "look").patience + GLIDE)
    thought = getattr(prog, "notes", {}).get("think_s", 0.)         # what the planner itself says; the record shows it
    if options.get("clear") and hasattr(prog, "clear"):
        seconds["clear"] = prog.clear.duration
    r, way = settings(retry, "retry"), enter.t1 - enter.t0
    search = core.SETUP + core.CHECK * sum(retry.POSES) * len(r.along)
    again = grip.t1 - grip.t0 + way + search + seconds["feel"] * (not options.get("feel")) + seconds["look"] * bool(options.get("look"))
    seconds["retry"] = r.tries * again + (r.tries + 1) * (way + LEAVE)      # the last failure is left as well
    edge = getattr(prog, "notes", {}).get("edge")
    return {**{k: v for k, v in seconds.items() if options.get(k)}, **({"think": thought} if thought else {}), **({"edge": edge["settings"]["limit"]} if edge else {})}


class Robot(g7.G7Robot):
    def __init__(self, c, plan, options=None, camera=None, **kw):
        self.allowed, self.used = allowance(plan, options or {}), Counter()
        longer = copy.deepcopy(plan)
        longer.duration = plan.duration + sum(self.allowed.values())        # recorders and the time limit are sized from this
        self.camera = camera                        # plant.camera.Camera, or None
        super().__init__(c, longer, **kw)
        self.plan.duration = self.task.stop = plan.duration
        self.extra = 0.
        self.attempts = 1
        self.grip = self.task.grip, self.task.take
        self.gripped = False

    def step(self, command):
        t = round(self.i * self.dt, 7)
        phase, waits = command.phase, command.phase[:1] == "+"
        if waits:
            tick = self.count * self.dt
            self.extra += tick
            self._charge(t, "retry" if self.gripped else OPTION.get(phase) or OPTION.get(phase.split()[0]), tick)
            for name in WINDOWS:
                value = getattr(self.task, name)
                if value is not None and value > t - 1e-6:
                    setattr(self.task, name, value + tick)
        elif self.state == "enabled":
            local = round(t - self.extra, 7)
            if phase == "Grip" and self.plan.phase(local) != "Grip":
                self._again(t)
            elif phase != self.plan.phase(local):
                self._late(t)
            self.gripped |= phase == "Grip"
        reading = super().step(command)
        if waits and self.task.item.xpos[2] - self.task.origin[2] > LIFTED:
            self._late(t)
        return reading

    def _late(self, t):
        self.mon.t, self.mon.delta = t, self.count * self.dt
        self.mon.flag("schedule", True)

    def _charge(self, t, option, seconds):
        self.used[option or "none"] += seconds
        if self.used[option or "none"] > self.allowed.get(option, 0.) + 1e-6:
            self._late(t)

    def _again(self, t):
        old = self.task
        if old.lift > LIFTED:
            self._late(t)                           # it was carried: a new attempt would hide a drop
        task = Task(self.mon, old.d, self.plan)
        late = t - self.grip[0]
        for name in WINDOWS:
            value = getattr(task, name)
            if value is not None:
                setattr(task, name, value + late)
        self._charge(t, "retry", late - self.extra)     # the failed grip itself
        self.extra = late
        task.offset, task.origin, task.goal = old.offset, old.origin, old.goal
        task.max_pre = max(old.max_pre, float(np.linalg.norm(old.item.xpos - old.origin)))
        task.tilt, task.trace = old.tilt, old.trace
        self.task = task
        self.attempts += 1

    def _read(self):
        reading = super()._read()
        return replace(reading, look=self.camera.frame(self, reading)) if self.camera else reading

    def score(self):
        row = super().score()
        row["metrics"].update(attempts=self.attempts, extra_s=self.extra, extra=dict(self.used), allowed=self.allowed)
        return row
