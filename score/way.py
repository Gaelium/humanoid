"""How the article came to the place where it ends: carried there, or pushed.
DRAFT
"""
import base64
from math import atan2, degrees
import zlib

import numpy as np

A, B, OTHER, REST, SHUT = 3, 12, 16, 32, dict(a=64, b=128)     # bits of a tick: pads of hand a and b on the handle, another part of the robot on the article, the article on
                                                    # anything that is no robot, hand a or b sent to close


class Way:
    def __init__(self):
        self.robot, self.rows = None, []

    def _start(self, robot):
        self.robot, task = robot, robot.task
        self.pads = {g: 1 << 2 * n + i for n, pads in enumerate(task.pad) for i, g in enumerate(sorted(pads))}
        self.place = robot.v.geom_xpos[next(iter(task.handle))] if task.furniture else task.item.xpos      # views: they follow the simulation
        self.turn = task.item.xmat

    def __call__(self, robot, t, phase, closed, pairs):
        if self.robot is None:
            self._start(robot)
        seen, mine, own, handle = 0, robot.task.object, robot.mon.robot, robot.task.handle
        for a, b in pairs:
            if b in mine:
                if a in own:
                    seen |= self.pads.get(a, OTHER) if b in handle else OTHER
                elif a not in mine:
                    seen |= REST
            elif a in mine and b not in own:
                seen |= REST
        for k in closed:
            seen |= SHUT[k]
        r = self.turn
        self.rows.append((t, *self.place.tolist(), atan2(r[3], r[0]), float(r[8]), seen))

    def track(self):
        """Every tick, for studies: base64 of zlib of float32 rows (t, x, y, z, heading, cosine of the tilt, bits)."""
        return base64.b64encode(zlib.compress(np.array(self.rows, dtype="<f4").tobytes(), 6)).decode()
