"""One robot interface for the simulated robot, the mock arm and the AM-ARM200.

A controller is any object with ``step(reading) -> Command | None`` (None = finished). The loop is

    reading = robot.connect(); robot.enable()
    while (command := controller.step(reading)) is not None:
        reading = robot.step(command)      # sends, waits one period, returns the newest reading
    robot.stop("done")

and is the same code for all three robots. Rules:

* A controller holds a ``RobotSpec`` and readings, never a robot, a simulator object, the true
  room, the injected errors or a hidden seed.
* SI units. Joint order is the order of ``spec.arms[tag]``. Jaw opening is the TOTAL gap between
  the finger faces in metres; jaw force is newtons per jaw. Ticks exist only inside a driver.
* Noise, coarseness, delay and lost readings are applied by the robot, never by the controller.
* Use ``reading.t``, not a tick count: the simulated robot runs at 5 ms, the arm at 40 ms or as fast as its servos
  answer.
* ``stop`` is latched. Only an explicit ``clear`` leaves the stopped state and nothing reconnects by
  itself. ``Stopped.torque_cut`` is True, False or None (unknown): on a hung or dead bridge the arm
  stays powered and only the owner's power switch removes torque.
"""
from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Mapping, Optional

import numpy as np

STOPS = ("done", "lost_messages", "deadman", "disconnect", "overload", "overtemp", "joint_limit",
         "owner_key", "bus_error", "bus_hang", "solver", "internal", "low_voltage", "servo_restart", "bad_reading")


class Stopped(Exception):
    def __init__(self, reason, detail="", torque_cut=None):
        if reason not in STOPS:
            raise ValueError(f"Unknown stop reason {reason}")
        super().__init__(f"{reason}: {detail}" if detail else reason)
        self.reason, self.detail, self.torque_cut = reason, detail, torque_cut


@dataclass(frozen=True)
class Joint:
    name: str
    role: str               # lift, pan, shoulder, elbow, wrist_yaw, wrist_pitch, wrist_roll
    unit: str               # "m" or "rad"
    lower: float
    upper: float
    max_speed: float        # per second
    effort: float           # N or N m at full scale of ``load``
    reports_load: bool      # False for open-loop steppers


@dataclass(frozen=True)
class Jaw:
    max_open: float         # m, total gap
    max_force: float        # N per jaw
    max_speed: float        # m/s, total gap


@dataclass(frozen=True)
class RobotSpec:
    name: str
    source: str                             # "sim", "mock" or "real"
    arms: Mapping[str, tuple]               # tag -> tuple of Joint
    jaws: Mapping[str, Jaw]
    period_s: float
    stale_s: float                          # a robot stops or freezes after this long without a command
    wrist_force: bool = False               # one axial load cell per hand
    base: Optional[str] = None              # None, or "diff" for a differential base (x reference)
    max_load: float = .9                    # fraction of full scale that trips an overload stop
    max_temp_c: float = 65.
    notes: Mapping[str, object] = field(default_factory=dict)


@dataclass(frozen=True)
class Grip:
    """Jaw command: an opening, or a closing force once the fingers should squeeze."""
    open_m: float
    force_N: Optional[float] = None


@dataclass
class Command:
    t: float                                # controller time this command is meant for, s
    q: Mapping[str, np.ndarray]             # joint goals per arm
    jaw: Mapping[str, Grip]
    base: Optional[tuple] = None            # (x reference m, feedforward speed m/s)
    phase: str = ""                         # label for the record and the scorer


@dataclass(frozen=True)
class Look:
    """One processed camera measurement of the article, in the start frame of the base."""
    t: float                                # exposure time, s
    valid: bool
    pose: Optional[np.ndarray] = None       # x, y, z, yaw
    sigma: Optional[np.ndarray] = None
    image: Optional[np.ndarray] = None


@dataclass(frozen=True)
class Reading:
    t: float                                # time the controller receives this, s
    age: float                              # how old the measurement is, s
    fresh: bool                             # False: lost, the previous values are repeated
    q: Mapping[str, np.ndarray]
    load: Mapping[str, np.ndarray]          # signed fraction of full scale, NaN where not reported
    jaw: Mapping[str, float]                # measured opening, m
    jaw_load: Mapping[str, float]           # fraction of full scale, NaN where not reported
    wrist_N: Mapping[str, Optional[float]]  # force on the hand along its approach axis, or None
    base: Optional[tuple] = None            # odometry (x, yaw)
    temp_c: Optional[Mapping[str, np.ndarray]] = None
    volts: Optional[float] = None
    look: Optional[Look] = None


class Kinematics(ABC):
    """TCP poses are (p, R): position in the base start frame, and a rotation whose columns are the
    approach, closing and width axes of the hand (``fable.kin.hand_axes``)."""

    @abstractmethod
    def fk(self, q, base_x=0.):
        """-> (p (3,), R (3, 3))"""

    @abstractmethod
    def ik(self, p, R, near, base_x=0.):
        """-> (q, ok, margin). Callers must check ``ok``; margin is the distance to the nearest bound."""

    def nudge(self, q, d, base_x=0.):
        """Joint goals that move the TCP by ``d`` (m) with the same orientation, or (q, False)."""
        p, R = self.fk(q, base_x)
        goal, ok, _ = self.ik(p + np.asarray(d, dtype=float), R, q, base_x)
        return (goal, True) if ok else (np.asarray(q, dtype=float), False)


class Robot(ABC):
    spec: RobotSpec
    kin: Mapping[str, Kinematics]
    state = "disconnected"                  # disconnected, idle, enabled, stopped

    @abstractmethod
    def connect(self) -> Reading: ...

    @abstractmethod
    def enable(self) -> None: ...

    @abstractmethod
    def step(self, command: Command) -> Reading:
        """Check limits, send, wait one period, check the readback. Raises ``Stopped``."""

    @abstractmethod
    def stop(self, reason, detail="") -> None: ...

    @abstractmethod
    def clear(self) -> None: ...

    def close(self) -> None: ...


def limit_problem(spec, q, slack=0.):
    """First joint outside its limits, as text, or None. Every robot applies this to commands and readback."""
    for tag, joints in spec.arms.items():
        for value, j in zip(q[tag], joints, strict=True):
            if not (j.lower - slack <= value <= j.upper + slack):
                return f"{tag}.{j.name}={value:.4f} {j.unit} outside [{j.lower:.4f}, {j.upper:.4f}]"
    return None
