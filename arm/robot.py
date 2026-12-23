"""The AM-ARM200, real or mock, behind ``rig.api.Robot``.

One cycle of ``step``: check the command, move the goals towards it no faster than the speed cap, send, wait
out the period, read all seven servos, check the reading. Any failure latches a stop: torque off is asked for
once and nothing is sent after that. No code here reconnects.

What the bridge does and does not do (arm/bridge/server.py): it knows no joint limits; its own heat and load
watch looks at one servo per 0.15 s and wants three strikes, so it needs 2 to 3 s; its load threshold is 0.9 of
full scale while its torque limit is 0.6, so if a servo reports load as the drive it applies, a stalled joint
never reaches the threshold. The limits below are therefore under 0.6 and are checked here every cycle.

``torque_cut`` is True only when the bridge confirmed torque off after the stop, False when it answered that the
bus call failed, None when nobody can know. On anything but True the arm may still be powered: the owner is told
to cut power.
"""
from dataclasses import dataclass
import time

import numpy as np

from rig import api
from . import kin as K
from .bf.servo_log import mapping_from_profile, rad_to_ticks, ticks_to_rad
from .link import LinkError
from .setup import guard, guard_motion

CUT_POWER = "*** STOPPED, TORQUE MAY STILL BE ON. Owner: switch the arm's power off now. ***"
TAG = "a"


@dataclass(frozen=True)
class Limits:
    max_load: float = .5        # of full scale, joints and jaw; must stay under the bridge's 0.6 torque limit
    max_temp_c: float = 60.     # bridge: 65
    strikes: int = 2            # consecutive readings beyond a limit; one bad byte must not stop the arm
    slack: float = .03          # rad beyond the planning limits that a reading may show
    late_s: float = .35         # our own dead-man: a controller that thinks longer than this has lost the arm
    lost: int = 4               # consecutive readings with a servo missing
    max_speed: float = 1.       # rad/s of the goals; bridge notes and bimanual-fold cap the mirror at 2.0
    trim: float = .02           # rad the goals may lead the command to make up for sag; bounds the push into a table
    behind: tuple = (.35, .06)  # rad a joint may trail a moving goal, and one that has rested for 0.6 s
    start_rad: float = .10      # the arm must be this close to where the program starts


def spec_for(config, limits=Limits()):
    full = K.servos()
    lower, upper = K.limits().T
    joints = tuple(api.Joint(n, r, "rad", float(a), float(b), limits.max_speed, full[n], True)
                   for n, r, a, b in zip(K.JOINTS, K.ROLES, lower, upper))
    return api.RobotSpec(
        name=f"am-arm200-{config.jaw}", source=config.source, arms={TAG: joints},
        jaws={TAG: api.Jaw(.048 if config.jaw == "parallel48" else .080, 15., .04)}, period_s=.025, stale_s=limits.late_s,
        max_load=limits.max_load, max_temp_c=limits.max_temp_c,
        notes=dict(one_sided_jaw=True, finger=K.FINGER[config.jaw], closed_m=max(0., K.jaw_map(config.jaw).opening[-1]), start_rad=limits.start_rad,
                   calibrated=bool(config.profile.get("calibrated"))))


class ArmRobot(api.Robot):
    """``link``: arm.link.Link. ``kinematics``: arm.kin.ArmKinematics of the fitted jaw. ``hold``: for the real arm,
    called before torque goes off at the end of a finished program; it keeps the arm holding until the owner has a
    hand on it."""

    def __init__(self, config, link, kinematics, limits=Limits(), clock=time.monotonic, sleep=time.sleep, tell=print, hold=None, owner=False):
        guard(config, owner)                        # nothing below exists for a real arm without the owner
        if limits.max_load >= .6:
            raise ValueError("A load limit at or above the bridge's 0.6 torque limit would never trip")
        self.config, self.link, self.limits, self.clock, self.sleep, self.tell, self.hold = config, link, limits, clock, sleep, tell, hold
        self.kin = {TAG: kinematics}
        self.jaw_map = kinematics.jaw
        self.spec = spec_for(config, limits)
        self.mapping = mapping_from_profile(config.profile)
        self.ids = [m["servoId"] for m in self.mapping]
        gain = config.profile["actuatorConfig"]["perJoint"][self.mapping[6]["jointName"]]["kp"]
        full = K.servos()["gripper"] / (.0125 if config.jaw == "parallel48" else 1.)
        self.jaw_kp, self.jaw_full = gain, full     # joint effort per joint unit, and at full scale
        self.state, self.why, self.stopped_at, self.told_at = "disconnected", None, None, None
        self.key_at = None
        self.sent = self.raw = None                 # ticks of the last write and read, in servo order
        self.writes = 0
        self.strikes = {}
        self.missing = 0
        self.trim = np.zeros(6)
        self.jaw_seen, self.pushing = [], 0.
        self.span = K.limits().T

    # --- states ------------------------------------------------------------------------------
    def connect(self):
        if self.state == "disconnected":
            self.connect_only()
        elif self.state != "idle":
            raise api.Stopped(*(self.why or ("internal", "already enabled")))
        return self.look()

    def look(self):
        """A reading while torque is off."""
        if self.state != "idle":
            raise api.Stopped(*(self.why or ("internal", f"look from {self.state}")))
        try:
            self.reading = self._read(first=True)
        except LinkError as e:
            self.fail(e.reason, e.detail)
        return self.reading

    def connect_only(self):
        """Once: a second connect would clear the bridge's own safety trip."""
        if self.state != "disconnected":
            raise api.Stopped(*(self.why or ("internal", "connect only once")))
        self.t0 = self.clock()
        try:
            self.link.connect_bus(self.config.port, self.config.profile["defaultBaudRate"], self.ids, self.config.profile["busProtocol"])
        except LinkError as e:
            self.stop(e.reason, e.detail)
            raise api.Stopped(*self.why) from None
        driver, dead = self.link.bridge.get("driver"), self.link.bridge.get("watchdogMs")
        if (driver == "mock") != (self.config.source == "mock") or not dead or dead > 700:
            self.stop("internal", f"bridge runs driver {driver} with a dead-man of {dead} ms, not what {self.config.source} needs")
            raise api.Stopped(*self.why)
        self.state = "idle"

    def enable(self):
        if self.state != "idle":
            raise api.Stopped(*(self.why or ("internal", f"enable from {self.state}")))
        guard_motion(self.config)
        problem = api.limit_problem(self.spec, self.reading.q)
        if problem:
            self.stop("joint_limit", "at power-on: " + problem)
            raise api.Stopped(*self.why)
        self.goal = np.r_[self.reading.q[TAG], self._joint7(self.raw)]
        try:
            self._write(self.goal)                  # goals = present pose, so nothing snaps when torque comes on
            self.link.set_torque(True)
        except LinkError as e:
            self.stop(e.reason, e.detail)
            raise api.Stopped(*self.why) from None
        self.asked = self.goal[:6].copy()
        self.at = self.moved = self.clock()
        self.state = "enabled"

    def key(self):
        """The owner's stop key. Runs in the key's thread: ask for torque off at once, the loop does the rest."""
        self.key_at = self.key_at or self.clock()
        try:
            self.link.shout_estop()
        except Exception:
            pass                                    # the loop's own stop will find and report the dead link

    def stop(self, reason, detail=""):
        if self.state == "stopped":
            return
        if reason == "done" and self.hold and self.state == "enabled":
            self.hold(self)
            if self.state == "stopped":
                return
        self.state = "stopped"
        self.stopped_at = self.clock()
        cut = None
        try:
            self.link.request("estop")
            cut = True
        except LinkError as e:
            cut = False if e.refused else None
            detail = f"{detail}; torque off: {e}" if detail else f"torque off: {e}"
        self.why, self.told_at = (reason, detail, cut), self.clock()
        if cut is not True:
            self.tell(CUT_POWER)

    def keep_cutting(self, seconds, pause=.1):
        """After a stop that could not confirm torque off: go on asking for it, nothing else. -> confirmed or not.
        ``why`` keeps what was known at the stop."""
        end = self.clock() + seconds
        cut = self.why[2] is True
        while not cut and self.clock() < end:
            try:
                self.link.request("estop")
                cut = True
            except LinkError:
                self.sleep(pause)
        return cut

    def clear(self):
        """Leaves a stop, by the owner's decision only: this link is closed for good, and a new robot must be made."""
        self.close()
        self.state = "closed"

    def close(self):
        if self.state in ("idle", "enabled"):
            self.stop("done")
        self.link.close()                           # the bridge cuts torque when its client leaves

    def fail(self, reason, detail=""):
        self.stop(reason, detail)
        raise api.Stopped(*self.why)

    # --- the cycle ---------------------------------------------------------------------------
    def step(self, command):
        if self.state != "enabled":
            raise api.Stopped(*(self.why or ("internal", "not enabled")))
        now = self.clock()
        dt = now - self.at
        if self.key_at is not None:
            self.fail("owner_key", "stop key")
        if dt > self.limits.late_s:
            self.fail("deadman", f"no command for {dt:.2f} s")
        problem = api.limit_problem(self.spec, command.q)
        if problem:
            self.fail("joint_limit", "command: " + problem)
        grip, jaw = command.jaw[TAG], self.spec.jaws[TAG]
        if not (-.001 <= grip.open_m <= jaw.max_open + .001) or (grip.force_N is not None and not 0. < grip.force_N <= jaw.max_force):
            self.fail("joint_limit", f"command: jaw {grip}")
        most, was = self.limits.max_speed * min(dt, .1), self.goal[:6].copy()
        self.goal[:6] += np.clip(command.q[TAG] - self.goal[:6], -most, most)
        if grip.force_N is None and self.reading.fresh and np.abs(command.q[TAG] - self.asked).max() < .005 * dt:
            # A position servo sags under load. While the command rests, trim the goals until the reading is there.
            self.trim = np.clip(self.trim + 4. * min(dt, .1) * (self.asked - self.reading.q[TAG]), -self.limits.trim, self.limits.trim)
        self.asked = np.array(command.q[TAG], dtype=float)
        self.goal[6] = self._jaw(grip, min(dt, .1))
        try:
            self._write(np.r_[np.clip(self.goal[:6] + self.trim, *self.span), self.goal[6]])
            self.at = now
            self.moved = now if np.abs(self.goal[:6] - was).max() > 1e-4 else self.moved
            self.sleep(max(0., self.spec.period_s - (self.clock() - now)))
            self.reading = self._read()
        except LinkError as e:
            self.fail(e.reason, e.detail)
        if self.key_at is not None:
            self.fail("owner_key", "stop key")
        # Independent of the load reading: a joint that does not follow is blocked or deaf.
        gap = np.abs(self.goal[:6] - self.reading.q[TAG])
        rest = self.clock() - self.moved > .6
        self._strike("follow", self.reading.fresh and gap.max() > self.limits.behind[rest], "overload",
                     f"servo {self.ids[int(np.argmax(gap))]} stays {gap.max():.2f} rad behind its goal")
        return self.reading

    def _jaw(self, grip, dt):
        """Next goal of servo 7. An opening is a position. A force is a position servo pushed past the contact:
        once the load shows contact, no further than force / gain."""
        q, g, m = self._joint7(self.raw), self.goal[6], self.jaw_map
        most = self.spec.jaws[TAG].max_speed * dt / m.slope(q)
        now = self.clock()
        if grip.force_N is None:
            self.jaw_seen, self.pushing = [], now
            return g + float(np.clip(m.to_joint(grip.open_m) - g, -most, most))
        effort = grip.force_N * m.slope(q)
        self.jaw_seen = [(t, x) for t, x in self.jaw_seen if now - t < .35] + [(now, q)]
        span, speed = now - self.jaw_seen[0][0], 0.
        if span > .1:
            speed = max(0., q - self.jaw_seen[0][1]) / span
        still = now - self.pushing > .4 and speed < .2 * most / dt
        touching = still or abs(self.reading.jaw_load[TAG]) >= .5 * effort / self.jaw_full + .05    # 0.05: friction, a guess
        lead = effort / self.jaw_kp                 # a moving jaw trails its goal, so allow more until it touches,
        if not touching:                            # but never more than 0.4 of full scale if it hits something now
            lead = min(lead + .1 * most / dt, max(lead, .4 * self.jaw_full / self.jaw_kp))
        return min(max(g, q) + most, q + speed * dt + lead, m.joint[-1])     # q is one cycle old when the goal arrives

    def _joint7(self, ticks):
        return float(ticks_to_rad(ticks[6], self.mapping[6]))

    def _write(self, goal):
        ticks = [int(rad_to_ticks(v, m)) for v, m in zip(goal, self.mapping)]
        self.link.write_targets([{"id": i, "ticks": t} for i, t in zip(self.ids, ticks)])
        self.sent = ticks
        self.writes += 1

    def _strike(self, what, bad, reason, detail):
        self.strikes[what] = n = self.strikes.get(what, 0) + 1 if bad else 0
        if n >= self.limits.strikes:
            self.fail(reason, detail)

    def _read(self, first=False):
        a = self.clock()
        got = {s["id"]: s for s in self.link.read_state(self.ids)}
        b = self.clock()
        # Heat and load of whoever answered, also when another servo is silent.
        temp = np.array([float(got.get(i, {}).get("temperature") or 0.) for i in self.ids])
        load = np.array([m["sign"] * (got.get(i, {}).get("load") or 0.) for i, m in zip(self.ids, self.mapping)])
        hot, hard = int(np.argmax(temp)), int(np.argmax(np.abs(load)))
        self._strike("temperature", temp[hot] >= self.limits.max_temp_c, "overtemp", f"servo {self.ids[hot]} at {temp[hot]:.0f} C")
        self._strike("load", abs(load[hard]) >= self.limits.max_load, "overload", f"servo {self.ids[hard]} at load {load[hard]:+.2f}")
        whole = all(i in got and got[i].get("load") is not None and got[i].get("temperature") is not None for i in self.ids)
        self.missing = 0 if whole else self.missing + 1
        if not whole and (first or self.missing >= self.limits.lost):
            self.fail("lost_messages", f"servos {[i for i in self.ids if i not in got]} silent for {self.missing} readings")
        if not whole:
            r = self.reading
            return api.Reading(t=b - self.t0, age=r.age + b - self.t0 - r.t, fresh=False, q=r.q, load=r.load, jaw=r.jaw,
                               jaw_load=r.jaw_load, wrist_N=r.wrist_N, temp_c=r.temp_c, volts=r.volts)
        rows = [got[i] for i in self.ids]
        self.raw = [r["ticks"] for r in rows]
        q = np.array([float(ticks_to_rad(r["ticks"], m)) for r, m in zip(rows, self.mapping)])
        volts = min(r["voltage"] for r in rows) if all(r.get("voltage") is not None for r in rows) else None
        out = api.Reading(t=b - self.t0, age=.5 * (b - a), fresh=True, q={TAG: q[:6]}, load={TAG: load[:6]},
                          jaw={TAG: self.jaw_map.to_open(q[6])}, jaw_load={TAG: float(load[6])}, wrist_N={TAG: None},
                          temp_c={TAG: temp}, volts=volts)
        problem = api.limit_problem(self.spec, out.q, self.limits.slack)
        self._strike("limits", self.state == "enabled" and problem is not None, "joint_limit", f"reading: {problem}")
        return out


def record_spec(robot):
    """What a log needs to be read again without this code: joints, limits and the tick mapping."""
    s = robot.spec
    return dict(name=s.name, period_s=s.period_s, joints=[dict(name=j.name, lower=j.lower, upper=j.upper, effort=j.effort) for j in s.arms[TAG]],
                jaw=dict(max_open_m=s.jaws[TAG].max_open, joint=list(robot.jaw_map.joint)[::8] + [robot.jaw_map.joint[-1]],
                         open_m=list(robot.jaw_map.opening)[::8] + [robot.jaw_map.opening[-1]]), mapping=robot.mapping)
