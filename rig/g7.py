"""The simulated two-arm robot of the G7 benchmark behind ``rig.api.Robot``.

Physics, servo, delay, packet loss, monitors and gates are the inherited objects, called in the order
of ``fable.execute.run``; with no injected error the final state is bit-identical to it
(tests/test_rig.py). What is new is the wall between robot and controller: the controller gets
``Reading`` copies with noise, coarseness and delay applied here. Scoring lives on this side and is
read by the runner through ``score()`` after the run.
"""
from collections import deque
import copy
from dataclasses import asdict, dataclass, replace
from math import cos, sin

import mujoco as mj
import numpy as np

from fable import hardware, kin, servo as joint_servo
from robot import instruments
from robot.home import Task, state_hash
from robot.ledger import digest
from robot.monitor import Monitor
from robot.wrist_load import on_path

from . import api, kernel

ROLES = ("lift", "shoulder", "elbow", "wrist_yaw", "wrist_pitch", "wrist_roll")
# These are the joints of a plain fable.kin.Arm. The arm of another body (bodies/arms.py) brings its own ``roles`` and
# ``axial(force, q)`` where they differ.


@dataclass(frozen=True)
class Sensors:
    """Reading model. The figures are assumptions until package 4 fits real logs."""
    delay_ticks: int = 4            # 20 ms from measurement to controller
    loss: float = .01               # chance that a reading is lost and the last one repeats
    force_noise: float = .21        # N, one axial cell per hand (robot.landing constants)
    force_step: float = .1          # N
    force_filter: float = .30       # first-order, updated at 100 Hz
    load_noise: float = .02         # fraction of full scale
    load_step: float = .01
    load_filter: float = .20        # first-order, updated every 5 ms: about 25 ms lag
    load_joints: tuple = (3, 4, 5)  # lifts, shoulders and elbows are steppers and report nothing


class G7Kinematics(api.Kinematics):
    def __init__(self, arm):
        self.arm = arm

    @property
    def roles(self):
        return getattr(self.arm, "roles", ROLES)

    def axial(self, force, q):
        """Force along the hand axis, from the three forces in the frame of the wrist cut."""
        own = getattr(self.arm, "axial", None)
        if own:
            return own(force, q)
        pitch = q[4]                                # this cut frame turns with yaw only: z stays vertical
        return float(force[0] * cos(pitch) - force[2] * sin(pitch))

    def fk(self, q, base_x=0.):
        pose = kin.forward(self.arm, q, (base_x, 0., 0.))
        return pose[:3], kin.hand_axes(pose)

    def ik(self, p, R, near, base_x=0.):
        near = np.asarray(near, dtype=float)
        pitch = float(np.arcsin(np.clip(-R[2, 0], -1., 1.)))
        if abs(cos(pitch)) < 1e-6:                  # pointing straight down or up: roll is free, keep it
            roll = float(near[5])
            yaw = roll * np.sign(sin(pitch)) + float(np.arctan2(-R[0, 1], R[1, 1]))
        else:
            yaw, roll = float(np.arctan2(R[1, 0], R[0, 0])), float(np.arctan2(R[2, 1], R[2, 2]))
        best = None
        for branch in (1, -1):
            q, margin = kin.inverse(self.arm, np.array([*p, yaw, pitch, roll]), (base_x, 0., 0.), branch)
            q[1:4] = near[1:4] + kin.wrap(q[1:4] - near[1:4])
            q[5] = near[5] + kin.wrap(q[5] - near[5])
            far = float(np.abs(q - near).max())
            if best is None or (margin >= 0., -far) > (best[1] >= 0., -best[2]):
                best = q, float(margin), far
        return best[0], best[1] >= 0., best[1]

    def nudge(self, q, d, base_x=0.):
        if self.roles[0] == "lift" and d[0] == 0. and d[1] == 0.:       # a pure vertical axis
            out = np.array(q, dtype=float)
            out[0] += d[2]
            return out, bool(self.arm.lower[0] <= out[0] <= self.arm.upper[0])
        return super().nudge(q, d, base_x)


class Fixed(dict):
    """A dict that nobody can change, but that can be copied and pickled."""
    def _no(self, *_, **__):
        raise TypeError("read-only")

    __setitem__ = __delitem__ = __ior__ = clear = pop = popitem = setdefault = update = _no

    def __reduce__(self):
        return Fixed, (dict(self),)


def handed(robot):
    """(spec, kinematics) for a controller: copies that share nothing with the robot, limits and mappings read-only."""
    spec, kin = copy.deepcopy((robot.spec, dict(robot.kin)))
    for k in kin.values():
        for x in vars(k.arm).values():
            if isinstance(x, np.ndarray):
                x.flags.writeable = False
    return replace(spec, arms=Fixed(spec.arms), jaws=Fixed(spec.jaws), notes=Fixed(spec.notes)), Fixed(kin)


class PythonStepper:
    """The reference inner loop. A compiled stepper must give the same bits through ``block``."""
    name = "python"

    def __init__(self, robot):
        self.r = robot

    def block(self, i, n):
        """Integrate steps i .. i+n-1 with the per-step drive and audit code around each."""
        r = self.r
        for j in range(i, i + n):
            r.guides.before()
            r.wrist.drive.update(j)
            mj.mj_step(r.m, r.v)
            r.wrist.sample()
            r.guides.observe(j * r.dt)


class G7Robot(api.Robot):
    """``c`` is the settings dictionary of a planned program (``prog.c``, mode E, or A with ``world``).

    world     true room, when the program was planned in a different (believed) room
    zero      rotary encoder zero error to add, rad, shape (12,)     play   rotary play, rad
    build     makes the model, instead of ``fable.hardware.build``: score.conditions.builder shifts the whole scene
    held      the arms stand where they held their goal before the run: every rotary joint is off by minus ``zero``, so
              the encoders read the same as on a robot without it and the first reading gives no zero away. The motors
              rest in the middle of the play. False starts the true joints at the plan, for rows older than 23 December
    seed      seed of the reading noise; hidden from the controller
    observers called as f(robot, t, phase, closed, pairs) after scoring at each tick; read only. While f.near(robot) says
              so, the rest of the tick runs step by step with f.between(robot, t) after each. The bits stay the same
    """

    def __init__(self, c, plan, world=None, zero=None, play=None, sensors=Sensors(), seed=0, stepper=PythonStepper,
                 observers=(), held=True, build=None):
        if c["mode"] not in ("M", "E") and not (c["mode"] == "A" and world is not None):
            raise ValueError("Mode A needs the true room")
        # The scorer keeps its own copy: nothing a controller does can move its windows.
        self.plan = plan = copy.deepcopy(plan)
        self.c = c
        b, m, v, xml, _ = (build or hardware.build)(c if world is None else dict(c, room=world), plan)
        self.b, self.m, self.v = b, m, v
        self.assets = digest(xml.encode())
        self.servo = s = joint_servo.loop(b, m, v, c)
        rotary = m.jnt_type[s.jids] == mj.mjtJoint.mjJNT_HINGE      # of the joints that the body names, in the order of its slots
        if zero is not None:                        # before the wrist drive copies the zeros
            s.sensor.zero = s.sensor.zero + rotary * np.asarray(zero)
            if held:                                # the servo made above keeps the planned pose as its goal
                v.qpos[s.q] -= rotary * np.asarray(zero)
                goal = np.setdiff1d(np.arange(len(s.q)), s.wrist_index if s.wrist_clock else ())
                v.ctrl[s.ids[goal]] = v.qpos[s.q[goal]]     # else the motors pull in the first instant, and the force reading shows it
                mj.mj_forward(m, v)
        if play is not None:
            s.play = np.where(rotary, play, s.play)
        s.reach = min(1., plan.reach)
        self.mon = Monitor(b, m, v, s)
        self.task = Task(self.mon, c["room"] if world is None else world, plan)
        if world is not None:
            self.task.offset = c["room"]["drive"]
        self.metrics = {"program": plan.check, "initial_sha256": state_hash(v)}
        self.guides = self.mon.center_recorder(self.metrics)
        self.dt = b.dt
        self.count = round(.005 / b.dt)
        self.limit = round(plan.duration / b.dt)
        self.wrist = on_path(s, c, self.limit, plan.phase)
        self.i = 0
        self.observers = tuple(observers)
        self.stepper = stepper(self)
        self.sensors = sensors
        self.noise = np.random.default_rng([seed, 20261222])
        self.late = deque()
        self.last = None
        self.filtered = {}
        arms = {t: kin.Arm(k, b.d.link, b.d.shoulder, b.d.x0, b.d.offset, s.qmin[n * 6:n * 6 + 6].copy(), s.qmax[n * 6:n * 6 + 6].copy())
                for n, (t, k) in enumerate((("a", 1), ("b", -1)))}
        self.kin = {t: G7Kinematics(a) for t, a in arms.items()}
        self.spec = api.RobotSpec(
            name=c.get("design", "outboard155"), source="sim", period_s=.005, stale_s=.06, wrist_force=True, base="diff",
            arms={t: tuple(api.Joint(kin.AXES[k], self.kin[t].roles[k], "m" if not k else "rad", float(s.qmin[n * 6 + k]),
                                     float(s.qmax[n * 6 + k]), float(s.max_speed[n * 6 + k]), float(s.limit[n * 6 + k]),
                                     k in sensors.load_joints) for k in range(6)) for n, t in enumerate("ab")},
            jaws={t: api.Jaw(2 * .052, 31.5, .03) for t in "ab"}, notes=dict(sensors=asdict(sensors)))
        self.jaw_motor = [m.actuator(t + "input").id for t in "ab"]
        self.state = "idle"
        self.why = None
        self.last_tick = 0., []                     # time and contacts the scorer saw last

    # --- interface ---------------------------------------------------------------------------
    def connect(self):
        return self._read()

    def enable(self):
        if self.state == "stopped":
            raise api.Stopped("internal", "clear() first")
        self.state = "enabled"

    def stop(self, reason, detail=""):
        if self.state != "stopped":
            self.state, self.why = "stopped", (reason, detail)

    def clear(self):
        self.state, self.why = "idle", None

    @property
    def remaining(self):
        return self.limit - self.i

    def step(self, command):
        if self.state != "enabled":
            raise api.Stopped(*(self.why or ("internal", "not enabled")))
        if self.i >= self.limit:
            self.stop("done")
            raise api.Stopped("done", "program time is over")
        t = self.i * self.dt
        s = self.servo
        if t + 1e-7 < s.next:
            raise api.Stopped("internal", "lost servo tick")
        goals = np.stack([command.q["a"], command.q["b"]])
        closed = "".join(k for k in "ab" if command.jaw[k].force_N is not None)
        force = tuple(None if command.jaw[k].force_N is None else -command.jaw[k].force_N for k in "aabb")
        x, speed = command.base
        self.sent = command
        s.drive(goals, x, speed, close=instruments.Jaws(command.jaw["a"].open_m * .5, force=force))
        self.stepper.block(self.i, 1)
        if self.v.time < t or not np.isfinite(self.v.qpos).all():
            self.stop("solver", f"unstable at {t:.3f} s")
            raise api.Stopped(*self.why)
        pairs = self.mon.sample(t, self.count * self.dt, self.task.allowed)
        self.last_tick = t, pairs
        self.task.sample(t, self.count * self.dt, command.phase, *self._carried(t, command.phase, closed, pairs))
        for f in self.observers:
            f(self, t, command.phase, closed, pairs)
        close = [f for f in self.observers if hasattr(f, "near") and f.near(self)]
        if close:
            for j in range(self.i + 1, self.i + self.count):
                self.stepper.block(j, 1)
                for f in close:
                    f.between(self, j * self.dt)
        else:
            self.stepper.block(self.i + 1, self.count - 1)
        self.i += self.count
        return self._read()

    def _carried(self, t, phase, closed, pairs):
        """What the scorer gets to see. In the window in which the article is carried it raises an error when no hand is
        closed. Such a hand holds nothing: it is scored as the hand that should carry, without a pad on the article."""
        k = self.task
        if closed or phase == "Share" or not k.take - 1e-6 <= t < k.release - 1e-6:
            return closed, pairs
        return k.first_arm, [(-1, -1) if a in self.mon.pad and b in k.handle else (a, b) for a, b in pairs]

    # --- readings ----------------------------------------------------------------------------
    def _raw(self):
        s, v = self.servo, self.v
        if hasattr(s, "sensor"):
            enc, _ = s.sensor.position()
            gap, base = s.sensor.gap(), s.sensor.odometry()
        else:                                       # mode M, mechanical reference only
            enc, gap, base = v.qpos[s.q].copy(), v.qpos[s.gap_q].copy(), (float(v.qpos[0]), 0.)
        axial = [self.kin[t].axial(self.mon.forces[n], enc[n * 6:n * 6 + 6]) for n, t in enumerate("ab")]
        load = v.actuator_force[s.ids] / s.limit
        jaw = [float(v.actuator_force[k] / max(1e-9, self.m.actuator_forcerange[k, 1])) for k in self.jaw_motor]
        return enc.copy(), np.array(gap, dtype=float), (float(base[0]), float(base[1])), np.array(axial), load.copy(), np.array(jaw)

    def _smooth(self, key, value, rate):
        old = self.filtered.get(key)
        self.filtered[key] = value if old is None else old + rate * (value - old)
        return self.filtered[key]

    def _read(self):
        z, r = self.sensors, self.noise
        now = self.i * self.dt
        enc, gap, base, axial, load, jaw = self._raw()
        # Draw every tick, so that sensor settings never change another stream.
        n_force, n_load, n_jaw, lost = r.normal(size=2), r.normal(size=12), r.normal(size=2), r.random() < z.loss
        if (self.i // self.count) % 2 == 0:
            self._smooth("force", np.rint((axial + z.force_noise * n_force) / z.force_step) * z.force_step, z.force_filter)
        load = np.rint(self._smooth("load", load + z.load_noise * n_load, z.load_filter) / z.load_step) * z.load_step
        jaw = np.rint(self._smooth("jaw", jaw + z.load_noise * n_jaw, z.load_filter) / z.load_step) * z.load_step
        load[[k for k in range(12) if k % 6 not in z.load_joints]] = np.nan
        self.late.append(None if lost else (now, enc, gap, base, self.filtered["force"].copy(), load, jaw))
        packet = self.late.popleft() if len(self.late) > z.delay_ticks else self.late[0]
        fresh = packet is not None
        packet = self.last = packet or self.last or (now, enc, gap, base, self.filtered["force"].copy(), load, jaw)
        at, enc, gap, base, force, load, jaw = packet
        return api.Reading(t=now, age=now - at, fresh=fresh, q={t: enc[n * 6:n * 6 + 6].copy() for n, t in enumerate("ab")},
                           load={t: load[n * 6:n * 6 + 6].copy() for n, t in enumerate("ab")},
                           jaw={t: float(gap[2 * n] + gap[2 * n + 1]) for n, t in enumerate("ab")},
                           jaw_load={t: float(jaw[n]) for n, t in enumerate("ab")},
                           wrist_N={t: float(force[n]) for n, t in enumerate("ab")}, base=base)

    # --- scoring, for the runner only -------------------------------------------------------
    def score(self):
        """The row ``fable.execute.run`` would have filled. Call once, after the run. Also says when the run really ended, and
        whether that was too early for the scorer's final window (the last 0.3 s of the program). There it checks that the hands
        have let go. When it never got there, the hands of the last tick decide."""
        row = dict(assets_sha256=self.assets, end_s=round(self.i * self.dt, 7))
        if self.why and self.why[0] == "solver":
            t = self.i * self.dt
            row.update(outcome="fail", metrics={"instability_s": t}, events=["solver"], event_s={"solver": t}, cause="simulation")
            return row
        task, mon, metrics = self.task, self.mon, self.metrics
        t, pairs = self.last_tick
        row["early"] = t < task.stop - .30001
        if row["early"]:
            task.terminal_free = not any(a in mon.pad and b in task.handle for a, b in pairs)
        metrics.update(task.result(), final_sha256=state_hash(self.v))
        if task.audit is not None:
            metrics["support_audit"] = task.audit
        mon.events.update(task.failures)
        if getattr(self.servo, "stale", False):
            mon.flag("timeout", True)
        self.wrist.finish(metrics, mon)
        mon.finish(row, metrics)
        return row


STEPPERS = dict(python=PythonStepper, c=kernel.CStepper)   # the same bits; c falls back to python and says so in its name
