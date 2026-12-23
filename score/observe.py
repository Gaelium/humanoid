"""Read-only observer for ``rig.g7.G7Robot(observers=...)``: what the old scorer does not keep.

It reads contacts and poses once per 5 ms tick, after the scorer, and writes nothing into the simulation
(tests/test_score_run.py and score.run:neutral compare final states). Forces between two ticks are not seen, so the
peak of a touch is a lower bound for impacts shorter than 5 ms.

A touch is a fingertip geom (pad, strip, nose) on the supporting surface. It is deliberate when it starts with open
hands while the command's phase begins with "+feel", and ends within AFTER seconds of that phase. Its force is judged
later, in score/verdict.py. Any other forbidden contact, a fingertip in any other phase included, is an accident;
like in robot/monitor.py it counts as a collision after 20 ms without a break.
"""
from math import acos, atan2, degrees

import mujoco as mj
import numpy as np

TIP = ("pad", "strip", "nose")
FEEL = "+feel"
AFTER = .3              # s, order of 22 December 2026
GAP = .02               # s without contact that ends a touch: a finger that chatters makes one touch, not ten
DROP_MM = 10.           # free fall that counts as a drop (my pick)
KEPT = 60               # touches written out; the peak and the number cover all of them


class Observer:
    def __init__(self):
        self.robot = None
        self.phases, self.touches = [], []
        self.at_release = self.drop = self.air = self.other = None
        self.closed = ""
        self.run = 0.
        self.open = {}                                  # hand -> touch that has not ended
        self.felt = -1.                                 # last time in a feeling phase

    def _start(self, robot):
        self.robot, m = robot, robot.m
        self.name = name = [m.geom(i).name for i in range(m.ngeom)]
        self.tip = {i: n[0] for i, n in enumerate(name) if n[:1] in ("a", "b") and n[1:2] in ("l", "r") and n[2:] in TIP}
        self.support, self.object = robot.task.support, robot.task.object
        self.wrench = np.zeros(6)

    def __call__(self, robot, t, phase, closed, pairs):
        if self.robot is None:
            self._start(robot)
        task, mon = robot.task, robot.mon
        if not self.phases or self.phases[-1][0] != phase:
            self.phases.append([phase, round(t, 3)])
        if self.closed and not closed:                  # the hand opens; after a second grasp the last one counts
            self.at_release = dict(t=round(t, 3), **self.pose(task))
        self.closed = closed
        if not task.furniture:
            self.flight(t, phase, task.item.xpos[2], any((a in self.object) != (b in self.object) for a, b in pairs))
        force, geom, accident = {}, {}, False
        for j, (a, b) in enumerate(pairs):
            if a not in mon.robot or (a in mon.ground and b == mon.floor) or (a, b) in task.allowed:
                continue
            if a in self.tip and b in self.support:
                mj.mj_contactForce(robot.m, robot.v, j, self.wrench)
                k = self.tip[a]
                force[k] = force.get(k, 0.) + max(0., self.wrench[0])
                # The monitor calls strip and nose "pad". The contact itself has the right name.
                geom[k] = self.name[next(int(g) for g in robot.v.contact.geom[j] if int(g) in self.tip)]
            else:
                accident = True
        self.contact(t, phase, force, geom, accident, robot.count * robot.dt)

    def contact(self, t, phase, force, geom, accident, dt):
        """One tick of forbidden contacts. ``force``: newtons of each hand's fingertips on the support, if touching."""
        feeling = phase.startswith(FEEL)
        self.felt = t if feeling else self.felt
        for k in [k for k, z in self.open.items() if t - z["end"] > GAP + 1e-8]:
            del self.open[k]
        for k, f in force.items():
            z = self.open.get(k)
            if z is None:
                z = self.open[k] = dict(hand=k, start=t, end=t, peak_N=0., phase=phase, geom=geom[k], deliberate=feeling and not self.closed)
                self.touches.append(z)
            z["end"], z["peak_N"] = t, max(z["peak_N"], f)
            z["deliberate"] = z["deliberate"] and t - self.felt <= AFTER + 1e-8 and not self.closed
            accident = accident or not z["deliberate"]
        self.run = self.run + dt if accident else 0.
        if self.other is None and self.run + 1e-8 >= .02:
            self.other = round(max(0., t - .02), 4)

    def flight(self, t, phase, z, touched):
        if not touched:
            self.air = self.air or dict(t=round(t, 3), phase=phase, held=bool(self.closed), top=z)
            self.air["top"] = max(self.air["top"], z)
        if self.air and self.drop is None and 1000. * (self.air["top"] - z) >= DROP_MM:
            self.drop = {k: v for k, v in self.air.items() if k != "top"}
        if self.drop:
            self.drop["fall_mm"] = max(self.drop.get("fall_mm", 0.), 1000. * (self.air["top"] - z) if self.air else 0.)
        if touched:
            self.air = None

    @staticmethod
    def pose(task):
        p, r = task.item.xpos, task.item.xmat
        off = None if task.furniture else float(1000. * np.linalg.norm((p - task.goal)[:2]))
        return dict(xyz_mm=(1000. * p).tolist(), off_mm=off, above_mm=float(1000. * (p[2] - task.goal[2])),
                    tilt_deg=degrees(acos(np.clip(r[8], -1., 1.))), yaw_deg=degrees(atan2(r[3], r[0])))

    def report(self):
        k = self.robot.task
        return dict(windows=dict(grip=k.grip, take=k.take, share=k.share, release=k.release, stop=k.stop), phases=self.phases,
                    at_release=self.at_release, drop=self.drop, **self.contacts())

    def contacts(self):
        """accident_s: first accidental contact of 20 ms. feel_N, tip_N: highest peak of the deliberate and of all touches."""
        peaks = [z["peak_N"] for z in self.touches]
        return dict(accident_s=self.other, touch_count=len(peaks), touches=[dict(z, start=round(z["start"], 3), end=round(z["end"], 3))
                                                                           for z in self.touches[:KEPT]],
                    tip_N=max(peaks, default=None), feel_N=max((z["peak_N"] for z in self.touches if z["deliberate"]), default=None),
                    feel_s=min((round(z["start"], 3) for z in self.touches if z["deliberate"]), default=None))
