"""The simulated robot for controllers that need more time than the program, and the rules for scoring them.

The scorer's windows come from its own copy of the program, as in ``rig.g7``. A controller can move them in two
declared ways only, and with neither the run is bit-identical to ``G7Robot``:

* A phase that starts with "+" (feeling, looking, backing off) stops the scorer's program clock. Every window
  that has not begun moves later by the same time. The monitors (collision, drop, tip, loads) never stop.
* Phase "Grip" after a finished grip, before anything was lifted, starts a second attempt: a new set of windows,
  measured from the place where the article stood at the START of the run. Moving it more than 8 mm in a failed
  attempt still fails "disturb".

Any other phase out of step with the plan raises the event "schedule". ``attempts`` and ``extra_s`` are reported in
the metrics, so a scorer can show first-attempt and final success side by side.
"""
import copy
from dataclasses import replace

import numpy as np

from rig import g7
from robot.home import Task

SPARE = 60.                     # s a controller may add
WINDOWS = ("grip", "take", "release", "share", "stop")


class Robot(g7.G7Robot):
    def __init__(self, c, plan, spare=SPARE, camera=None, **kw):
        longer = copy.deepcopy(plan)
        longer.duration = plan.duration + spare     # recorders and the time limit are sized from this
        self.camera = camera                        # plant.camera.Camera, or None
        super().__init__(c, longer, **kw)
        self.plan.duration = self.task.stop = plan.duration
        self.extra = 0.
        self.attempts = 1
        self.grip = self.task.grip, self.task.take

    def step(self, command):
        t = round(self.i * self.dt, 7)
        phase = command.phase
        if phase[:1] == "+":
            tick = self.count * self.dt
            self.extra += tick
            for name in WINDOWS:
                value = getattr(self.task, name)
                if value is not None and value > t - 1e-6:
                    setattr(self.task, name, value + tick)
        elif self.state == "enabled":
            local = round(t - self.extra, 7)
            if phase == "Grip" and self.plan.phase(local) != "Grip":
                self._again(t)
            elif phase != self.plan.phase(local):
                self.mon.t = t
                self.mon.flag("schedule", True)
        return super().step(command)

    def _again(self, t):
        old = self.task
        if old.lift > .02:
            self.mon.flag("schedule", True)         # it was carried: a new attempt would hide a drop
        task = Task(self.mon, old.d, self.plan)
        late = t - self.grip[0]
        for name in WINDOWS:
            value = getattr(task, name)
            if value is not None:
                setattr(task, name, value + late)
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
        row["metrics"].update(attempts=self.attempts, extra_s=self.extra)
        return row
