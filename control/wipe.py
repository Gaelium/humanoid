"""The pressure of a wipe under a hand that is inclined by less than 30 degrees.

The program of a scrubber or a palm brush trims the height of the hand so that the worktop pushes back with 7 N (fable/skills_wipe.py, Regulator). It gets the vertical force from the load cell of the
hand, and rig/play.py passes that on only where the hand points down by more than 30 degrees (the sine of its pitch above .5). Under a flatter hand the regulator reads a constant: it takes the block for
unloaded, sinks by all it may, 6 mm in 5 s, presses with up to twice what it should and stands still from then on. The pads of the simple hand hold the block all the same. Those of the printed one
creep down along it, the press runs out after 73 to 86 mm of wiping, and the scorer asks for 120 (int-study15, trace of fresh7 259).

A hand inclined by .45 rad shows .435 of a vertical force along its axis: 3 N of 7, where noise, step and errors of the cell are some tenths. So the same reading divided by the same sine still serves.
Below ``steep`` it does not, and nothing changes there. What the hand feels along its axis is not only the worktop but the drag of the wipe too, where the hand points partly along the stroke: it adds
on the way out and takes away on the way back. At 30 degrees between hand and stroke's normal it hides the worktop on the way back altogether. So the drag is reckoned with as ``drag`` times the press,
and where less than ``steep`` of the press would be left in the reading the hand sinks slowly instead, by ``feed``, until the stroke turns: a hand that kept its height lost the press on the way back,
because the pads creep. ``drag`` is a guess about any kitchen block, and taken for true.
"""
from dataclasses import dataclass

import numpy as np

from .core import Part

SLOW = .005     # m/s below which the hand counts as standing


@dataclass(frozen=True)
class Settings:
    drag: float = .5            # of the press, the friction of a block on a worktop as it is reckoned with
    feed: float = .0001         # m/s
    steep: float = .3           # sine of the pitch from which on the cell is believed. .5 is what rig/play.py does without this. The same .3 as in control/feel.py


class Fed:
    """The regulator of the program, told the force where rig/play.py leaves it out."""

    def __init__(self, hook, ctl, settings, log):
        self.hook, self.ctl, self.s, self.log = hook, ctl, settings, log
        self.tag = "ab"[hook.i]
        self.last, self.rest = None, []
        self.pitch = [j.role for j in ctl.spec.arms[self.tag]].index("wrist_pitch")

    def zero(self):
        return float(np.mean(self.rest[len(self.rest) // 3:]))

    def __getattr__(self, name):
        return getattr(self.__dict__["hook"], name)

    def __call__(self, t, phase, goals, servo, mon):
        r, i = self.ctl.reading, self.hook.i
        down, f = float(np.sin(r.q[self.tag][self.pitch])), r.wrist_N[self.tag]
        if self.s.steep < down <= .5 and f is not None:
            p, R = self.ctl.kin[self.tag].fk(goals[i])
            way = p[:2] - (p if self.last is None else self.last)[:2]
            far = float(np.linalg.norm(way))
            along = float(way @ R[:2, 0]) / far if far > SLOW * self.ctl.step_s else 0.     # how far the hand points along the stroke, from -1 to 1
            seen, self.last = down + self.s.drag * along, p
            if phase == "Tare" or seen > self.s.steep or self.hook.zero is None:
                mon.forces[i][2] = -f / (down if phase == "Tare" else seen)
                if phase == "Tare":
                    self.rest.append(f)
                elif self.rest:                         # the zero was divided by another number
                    mon.forces[i][2] = -(f - self.zero()) / seen - self.zero() / down
            else:
                mon.forces[i][2] = self.hook.zero - self.hook.target
                self.hook.z = max(-self.hook.down, self.hook.z - self.s.feed * self.ctl.step_s)
        goals = self.hook(t, phase, goals, servo, mon)
        if phase == "Wipe":
            self.log.update(sunk_mm=round(1e3 * self.hook.z, 2), force_N=round(float(self.hook.force), 1))
        return goals


class Wipe(Part):
    def __init__(self, ctl, settings=Settings()):
        super().__init__(ctl)
        hook, item = ctl.hook, ctl.prog.c["room"]["item"]
        log = ctl.log["wipe"] = dict(on=False, why=None)
        if item not in ("scrubber", "palmbrush") or not hasattr(hook, "zero"):
            log["why"] = "no wipe"
            return
        tag = "ab"[hook.i]
        if [j.role for j in ctl.spec.arms[tag]][0] != "lift":
            log["why"] = "this arm has no lift, and rig/play.py takes its pitch from the kinematics"
            return
        seg = next(s for s in ctl.prog.segments if s.name == "Wipe")
        down = float(np.sin(seg.q0[hook.i][4]))
        log["down"] = round(down, 3)
        if down > .5 + .02 or down <= settings.steep:
            log["why"] = "the hand points down enough" if down > .5 else "the cell of a hand as level as this does not see the worktop"
            return
        log["on"] = True
        ctl.hook = Fed(hook, ctl, settings, log)
