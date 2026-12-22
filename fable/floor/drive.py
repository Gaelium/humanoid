"""Planar pose tracking for the differential base on the inherited actuator and sensor models.

The inherited wheel law (``robot.machine.Servo.drive``) regulates the chassis x position and
holds the heading at zero. Here the reference is a pose of the axle midpoint (x, y, heading)
with feedforward speed and turn rate, tracked by a standard unicycle law with the inherited
gains (6 1/s along the track, 9 1/s on heading). Wheel speed commands keep the inherited
clip (7 rad/s) and the inherited velocity actuators (4.08 N m). Arms, jaws, delay, loss and
encoders are the inherited code paths through ``fable.servo``.

Mode M uses the true chassis pose. Mode E integrates the quantised wheel encoders with the
per-wheel scale error of ``robot.instruments.Sensors`` (dead reckoning; no other base sensor).
"""
import math

import numpy as np

from fable.servo import JointServo
from robot.instruments import Instrumented

AXLE = .16                # wheel axle ahead of the chassis origin (robot.machine.Build.base)
KX, KY, KPSI = 6., 20., 9.
CLIP = 7.


def wrap(a):
    return (a + math.pi) % (2. * math.pi) - math.pi


def axle_pose(v):
    """True pose of the axle midpoint from the chassis free joint."""
    w, z = v.qpos[3], v.qpos[6]
    psi = 2. * math.atan2(z, w)
    return np.array([v.qpos[0] + AXLE * math.cos(psi), v.qpos[1] + AXLE * math.sin(psi), wrap(psi)])


class FloorServo(JointServo):
    """Joint goals for the arms, planar pose reference for the base (mode M)."""
    base_ref = np.array([AXLE, 0., 0.])
    base_ff = (0., 0.)
    track_error = 0.

    def estimate(self):
        return axle_pose(self.v)

    def drive(self, goals, base_x=0., base_vel=0., close=None, **kw):
        super().drive(goals, 0., 0., close=close, **kw)
        x, y, psi = self.estimate()
        rx, ry, rpsi = self.base_ref
        vref, wref = self.base_ff
        c, s = math.cos(psi), math.sin(psi)
        ex, ey = c * (rx - x) + s * (ry - y), -s * (rx - x) + c * (ry - y)
        epsi = wrap(rpsi - psi)
        speed = vref * math.cos(epsi) + KX * ex
        turn = wref + KPSI * epsi + KY * vref * ey
        half = .5 * self.d.track
        self.v.ctrl[self.wheel] = np.clip([(speed - turn * half) / self.d.wheel_radius,
                                           (speed + turn * half) / self.d.wheel_radius], -CLIP, CLIP)
        self.track_error = max(self.track_error, math.hypot(ex, ey))


class FloorInstrumented(Instrumented, FloorServo):
    """Mode E: delayed lossy commands, quantised encoders, dead-reckoned base pose."""

    def __init__(self, b, m, v, c, home=0.):
        super().__init__(b, m, v, c, home)
        self.pose = axle_pose(v)                 # the start pose is known scene state
        self.ticks = self._wheels()

    def _wheels(self):
        s = self.sensor
        turns = np.rint(self.v.qpos[s.wq] * (4096 / math.tau)) * (math.tau / 4096)
        return turns * s.scale

    def estimate(self):
        now = self._wheels()
        left, right = now - self.ticks
        self.ticks = now
        ds, dpsi = .5 * (left + right), (right - left) / self.d.track
        mid = self.pose[2] + .5 * dpsi
        self.pose = np.array([self.pose[0] + ds * math.cos(mid), self.pose[1] + ds * math.sin(mid),
                              wrap(self.pose[2] + dpsi)])
        return self.pose


def loop(b, m, v, c):
    instrumented = c.get("instrument") and c["mode"] == "E"
    return FloorInstrumented(b, m, v, c) if instrumented else FloorServo(b, m, v)
