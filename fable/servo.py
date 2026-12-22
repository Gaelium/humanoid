"""Joint-space command interface on the inherited actuator, delay and sensor models.

``robot.machine.Servo.drive`` converts hand poses with a fixed outward-elbow
solution every control tick. A planner that chooses the elbow branch, moves
through joint space or repositions the chassis needs to command joints. These
classes replace only that conversion. Setpoint slew limits, backlash, effort
limits, gravity feedforward, wheel law, command delay, packet loss, encoder
quantization and all metrics are the inherited code paths.
"""
import math

import numpy as np

from robot.machine import Servo
from robot.instruments import Instrumented


class JointServo(Servo):
    """Mechanical-mode servo driven by 6 joint goals per installed arm."""

    def drive(self, goals, base_x=0., base_vel=0., close=None, errors=None, feed=None,
              wheel_obs=None, gravity=None):
        v, d = self.v, self.d
        self.next += 1 / d.rate
        goals = np.asarray(goals, dtype=float).ravel()
        self.viol = max(self.viol, float(np.max(np.maximum(self.qmin - goals, goals - self.qmax))))
        step = self.max_speed / d.rate
        self.slew = max(self.slew, float(np.max(abs(goals - self.last) / step)))
        self.last = goals
        old = self.raw
        self.raw = np.clip(np.clip(goals, self.qmin, self.qmax), old - step, old + step)
        self.cmd = np.clip(self.cmd, self.raw - self.play / 2, self.raw + self.play / 2)
        if gravity is None:
            bias = v.qfrc_bias[self.dof].copy()
            bias[::6] -= d.counter_kg * 9.81
        else:
            bias = gravity.copy()
        if feed is not None:
            bias += feed
        proposal = self.cmd + (bias + self.kd * ((self.raw - old) * d.rate)) / self.kp
        if errors is not None:
            proposal -= errors
        if self.wrist_clock:
            self.wrist_target = proposal[self.wrist_index]
            proposal[self.wrist_index] = v.ctrl[self.wrist_ids]
        v.ctrl[self.ids] = proposal
        if hasattr(close, "feedback"):
            close = close.feedback(self.gap())
        v.ctrl[self.fingers] = -d.squeeze if close is None else close
        x, yaw = (v.qpos[0], 2 * math.atan2(v.qpos[6], v.qpos[3])) if wheel_obs is None else wheel_obs
        speed = base_vel + 6.0 * (base_x - x)
        turn = -9.0 * yaw * d.track / 2
        v.ctrl[self.wheel] = np.clip([(speed - turn) / d.wheel_radius,
                                      (speed + turn) / d.wheel_radius], -7, 7)


class JointInstrumented(Instrumented, JointServo):
    """Execution-mode servo: ``Instrumented.drive`` reaches ``JointServo.drive`` through the MRO."""


def loop(b, m, v, c, home=0.):
    """Counterpart of ``robot.instruments.loop`` for joint goals."""
    instrumented = c.get("instrument") and c["mode"] in ("E", "A")
    s = JointInstrumented(b, m, v, c, home) if instrumented else JointServo(b, m, v)
    if b.sample is not None:
        s.play *= np.random.default_rng([b.sample, 112]).uniform(.85, 1.15, len(s.q))
    return s
