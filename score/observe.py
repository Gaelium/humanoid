"""Read-only observer for ``rig.g7.G7Robot(observers=...)``: what the old scorer does not keep.

It reads contacts and poses once per 5 ms tick, after the scorer, and writes nothing into the simulation
(tests/test_score_run.py compares final states). Contact forces between two ticks are not seen, so the
fingertip peak is a lower bound for impacts shorter than 5 ms.
"""
from math import acos, atan2, degrees

import mujoco as mj
import numpy as np

TIP = ("pad", "strip", "nose")
DROP_MM = 10.           # free fall that counts as a drop (my pick)


class Observer:
    def __init__(self):
        self.robot = None
        self.phases = []
        self.at_release = self.drop = self.air = self.first = self.other = None
        self.closed = ""
        self.peak = self.time = self.run = 0.
        self.where = None

    def _start(self, robot):
        self.robot, m = robot, robot.m
        name = [m.geom(i).name for i in range(m.ngeom)]
        self.name = name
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
        force, other, name = dict(a=0., b=0.), False, None
        for j, (a, b) in enumerate(pairs):
            if a not in mon.robot or (a in mon.ground and b == mon.floor) or (a, b) in task.allowed:
                continue
            if a in self.tip and b in self.support:
                mj.mj_contactForce(robot.m, robot.v, j, self.wrench)
                force[self.tip[a]] += max(0., self.wrench[0])
                name = self.name[a]
            else:
                other = True
        dt = robot.count * robot.dt
        if name:
            self.first = round(t, 3) if self.first is None else self.first
            self.time += dt
            if max(force.values()) >= self.peak:
                self.peak, self.where = max(force.values()), [name, phase, round(t, 3)]
        self.run = self.run + dt if other else 0.       # same 20 ms rule as robot.monitor
        if self.other is None and other and self.run + 1e-8 >= .02:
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
                    at_release=self.at_release, drop=self.drop, other_collision_s=self.other,
                    touch=None if self.first is None else dict(peak_N=self.peak, ms=1000. * self.time, first_s=self.first,
                                                               at_peak=self.where))
