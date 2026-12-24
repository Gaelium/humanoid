"""The AM-ARM200, real or mock, behind ``rig.api.Robot``.

One cycle of ``step``: check the command, move the goals towards it no faster than the speed cap, send, wait
out the period, read all seven servos, check the reading. Any failure latches a stop: torque off is asked for
once and nothing is sent after that. No code here reconnects.

What the bridge does and does not do (arm/bridge/server.py): it knows no joint limits; its own watch looks at one servo
per 0.15 s and wants three strikes for heat and load, so it needs 2 to 3 s. It must run with the limits of BRIDGE below:
its load stop lies under its torque limit, since a stalled servo reports no more than that limit. The limits here are
lower still and are checked every cycle, with the supply voltage and with everything a servo forgets when it restarts.

``torque_cut`` is True only when every servo confirmed torque off after the stop, False when the bridge answered that the
bus call failed, None when nobody can know. On anything but True the arm may still be powered: the owner is told
to cut power. Torque off lets the arm fall: it has no brakes.
"""
from dataclasses import dataclass
import time

import numpy as np

from rig import api
from . import kin as K, setup
from .bf.servo_log import mapping_from_profile, rad_to_ticks, ticks_to_rad
from .link import BRIDGE, LinkError

BAD, GOOD = 4, 1        # what a bad reading counts and what a good one takes back. So a fault in every reading stops after as many as Limits says, and one that
                        # shows in only every second, third or (servo silent: every third) fourth reading adds up and stops too
CUT_POWER = "*** STOPPED, TORQUE MAY STILL BE ON. Owner: switch the arm's power off now. ***"
TAG = "a"


@dataclass(frozen=True)
class Limits:
    max_load: float = .5        # of full scale, joints and jaw; must stay under the bridge's 0.6 torque limit
    max_temp_c: float = 60.     # bridge: 65
    strikes: int = 2            # bad readings in a row that stop the arm; one bad byte must not. See BAD and GOOD
    min_temp_c: float = 5.      # a servo in a room is warmer. One that says less has no thermometer, and its heat would go unnoticed
    slack: float = .03          # rad beyond the planning limits that a reading may show
    late_s: float = .35         # our own dead-man: a controller that thinks longer than this has lost the arm
    lost: int = 4               # readings in a row with a servo missing
    max_speed: float = .8       # rad/s of the goals, under the 0.86 that the bridge allows a servo. The plans peak at 0.7
    trim: float = .02           # rad the goals may lead the command to make up for sag; bounds the push into a table
    behind: tuple = (.35, .06)  # rad a joint may trail a moving goal, and one that has rested for 0.6 s
    behind_jaw: float = .25     # rad servo 7 may miss a resting opening by
    stuck: tuple = (.06, .2)    # rad and s that a goal may run ahead of a reading that does not change at all. Good mock arms came to .021, late ones to .057
    lying: float = .2           # share of full scale by which a servo's lag may say more than its load reading does. Good mock arms came to .13
    same: int = 20              # readings, all loads unchanged to the last digit while the arm moves
    jump: tuple = (.09, .28)    # share of full scale by which a load may change while every goal rests, for the large and the small servos
    slept_s: float = .2         # that the computer may have slept while the arm had torque
    min_volts: float = 9.5      # of a 12 V supply; the bridge's own limit
    start_rad: float = .10      # the arm must be this close to where the program starts


def asleep():
    """Grows by the time that this computer sleeps: one of the two clocks goes on then, the other stands still."""
    return time.clock_gettime(time.CLOCK_BOOTTIME) - time.clock_gettime(time.CLOCK_MONOTONIC)


def spec_for(config, limits=Limits()):
    full = K.servos()
    lower, upper = K.span(config.profile).T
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
        setup.guard(config, owner)                  # nothing below exists for a real arm without the owner
        if limits.max_load >= BRIDGE["limit"]:
            raise ValueError("A load limit at or above the bridge's torque limit would never trip")
        self.config, self.link, self.limits, self.clock, self.sleep, self.tell, self.hold = config, link, limits, clock, sleep, tell, hold
        self.kin = {TAG: kinematics}
        self.jaw_map = kinematics.jaw
        self.spec = spec_for(config, limits)
        self.mapping = mapping_from_profile(config.profile)
        self.ids = [m["servoId"] for m in self.mapping]
        motors = config.profile.get("actuatorConfig", {})       # Simulo's profile names no gain for the jaw
        gain = motors.get("perJoint", {}).get(self.mapping[6]["jointName"], {}).get("kp") or motors.get("defaultKp") or 80.
        full = K.servos()["gripper"] / (.0125 if config.jaw == "parallel48" else 1.)
        self.jaw_kp, self.jaw_full = gain, full     # joint effort per joint unit, and at full scale
        self.state, self.why, self.stopped_at, self.told_at = "disconnected", None, None, None
        m, act = kinematics.model, [kinematics.model.actuator(n).id for n in K.JOINTS]
        self.stiff = np.array([m.actuator_gainprm[a, 0] / full_ for a, full_ in zip(act, (K.servos()[n] for n in K.JOINTS))])    # load per rad of lag, by the model
        self.jump = np.array([limits.jump[K.servos()[n] < 5.] for n in K.JOINTS])
        self.asleep, self.slept = asleep if clock is time.monotonic else lambda: 0., 0.
        self.key_at = self.reading = None
        self.sent = self.raw = None                 # ticks of the last write and read, in servo order
        self.writes = 0
        self.strikes = {}
        self.missing = 0
        self.trim = np.zeros(6)
        self.jaw_seen, self.pushing = [], 0.
        self.span = np.array([[getattr(j, k) for j in self.spec.arms[TAG]] for k in ("lower", "upper")])
        self.seen = None                            # per joint: reading when it last changed, goal then, time since when the goal is away from it
        self.past, self.lags, self.calm = [], [], []
        self.was, self.still = None, 0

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
            found = self.link.connect_bus(self.config.port, self.config.profile["defaultBaudRate"], self.ids, self.config.profile["busProtocol"])["servos"]
        except LinkError as e:
            self.fail(e.reason, e.detail)
        driver = self.link.bridge.get("driver")
        if (driver == "mock") != (self.config.source == "mock"):
            self.fail("internal", f"the bridge runs driver {driver}, not what {self.config.source} needs")
        wrong = {k: self.link.bridge.get(k) for k, v in BRIDGE.items() if self.link.bridge.get(k) != v}
        if wrong:
            self.fail("internal", f"this is not the bridge of python -m arm.run bridge: it has {wrong} where {({k: BRIDGE[k] for k in wrong})} is needed")
        if sorted(s["id"] for s in found) != sorted(self.ids):
            self.fail("lost_messages", f"the bridge found servos {sorted(s['id'] for s in found)}, not {self.ids}")
        self.offsets = {s["id"]: s.get("homingOffset") for s in found}
        first = self.config.profile.get("calibrated") is not True       # before the joint check there is nothing to compare with, and no torque either
        moved = [] if first or self.config.source == "mock" and not any(j.get("homingOffsetRef") is not None for j in self.config.profile["joints"]) else setup.moved_zeros(self.config.profile, self.offsets)
        if moved:
            self.fail("internal", "the calibration no longer holds: " + "; ".join(moved))
        self.state = "idle"

    def enable(self):
        if self.state != "idle":
            raise api.Stopped(*(self.why or ("internal", f"enable from {self.state}")))
        setup.guard_motion(self.config)
        while any(self.strikes.values()):           # one more look clears a bad byte, or stops here with torque still off
            self.look()
        problem = api.limit_problem(self.spec, self.reading.q)
        if problem:
            self.fail("joint_limit", "at power-on: " + problem)
        self.goal = np.r_[self.reading.q[TAG], self._joint7(self.raw)]
        try:
            self._write(self.goal)                  # goals = present pose, so nothing snaps when torque comes on
            self.link.set_torque(True)
        except LinkError as e:
            self.fail(e.reason, e.detail)
        self.asked = self.goal[:6].copy()
        self.at = self.clock()
        self.slept = self.asleep()
        self.moved, self.anchor = np.full(7, self.at), self.goal.copy()
        self.rests = self.at                        # since when every goal of the arm rests
        self.seen = self.goal.copy(), self.goal.copy(), np.full(7, self.at)
        self.state = "enabled"

    def key(self):
        """The owner's stop key. Runs in the key's thread: ask for torque off at once, the loop does the rest."""
        self.key_at = self.key_at or self.clock()
        try:
            self.link.shout_estop()
        except Exception:
            pass                                    # the loop's own stop will find and report the dead link

    def stop(self, reason, detail=""):
        """Torque off. After "done", which only the loop says and only when the controller had no more to do, the arm first holds its
        pose until the owner has a hand on it."""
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
        if self.state == "enabled":
            self.stop("internal", "closed while the arm had torque")
        elif self.state == "idle":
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
        self._awake()
        problem = api.limit_problem(self.spec, command.q)
        if problem:
            self.fail("joint_limit", "command: " + problem)
        grip, jaw = command.jaw[TAG], self.spec.jaws[TAG]
        if not (-.001 <= grip.open_m <= jaw.max_open + .001) or (grip.force_N is not None and not 0. < grip.force_N <= jaw.max_force):
            self.fail("joint_limit", f"command: jaw {grip}")
        most, was = self.limits.max_speed * min(dt, .1), self.goal.copy()
        self.goal[:6] += np.clip(command.q[TAG] - self.goal[:6], -most, most)
        if grip.force_N is None and self.reading.fresh and np.abs(command.q[TAG] - self.asked).max() < .005 * dt:
            # A position servo sags under load. While the command rests, trim the goals until the reading is there.
            self.trim = np.clip(self.trim + 4. * min(dt, .1) * (self.asked - self.reading.q[TAG]), -self.limits.trim, self.limits.trim)
        self.asked = np.array(command.q[TAG], dtype=float)
        self.goal[6] = self._jaw(grip, min(dt, .1))
        try:
            self._write(np.r_[np.clip(self.goal[:6] + self.trim, *self.span), self.goal[6]])
            self.at = now
            went, far = np.abs(self.goal - was) > 1e-4, np.abs(self.goal - self.anchor) > .02
            self.moved[far], self.anchor[far] = now, self.goal[far]     # a goal that only trembles rests
            if went[:6].any() or grip.force_N is None and went[6]:
                self.rests = now
            self.sleep(max(0., self.spec.period_s - (self.clock() - now)))
            self.reading = self._read()
        except LinkError as e:
            self.fail(e.reason, e.detail)
        if self.key_at is not None:
            self.fail("owner_key", "stop key")
        self._awake()
        self._follow(grip.force_N is None)
        self._weigh(command.phase)
        return self.reading

    def _awake(self):
        gap = self.asleep() - self.slept
        if gap > self.limits.slept_s:
            self.fail("deadman", f"this computer slept for {gap:.0f} s while the arm had torque")

    def _follow(self, opening):
        """Independent of the load reading: a joint that does not follow is blocked, deaf or limp, and one whose reading does not change
        at all while its goal goes away has lost its encoder and may be running. opening: servo 7 has a place to go to, no force."""
        if not self.reading.fresh:
            return
        t, q = self.clock(), np.r_[self.reading.q[TAG], self._joint7(self.raw)]
        gap, rest = np.abs(self.goal - q), t - self.moved > .6
        over = gap / np.r_[np.where(rest[:6], self.limits.behind[1], self.limits.behind[0]), self.limits.behind_jaw if opening and rest[6] else np.inf]
        k = int(np.argmax(over))
        self._strike("follow", over[k] > 1., "overload", f"servo {self.ids[k]} stays {gap[k]:.2f} rad behind its goal")
        was, goal, since = self.seen
        changed = np.abs(q - was) > 2.5 / 651.9     # ticks: the last digit of a resting encoder flickers
        was[changed], goal[changed] = q[changed], self.goal[changed]
        away = np.abs(self.goal - goal)
        since[changed | (away < .02)] = t
        still = (away > self.limits.stuck[0]) & (t - since > self.limits.stuck[1]) & np.r_[np.ones(6, bool), opening]
        k = int(np.argmax(still))
        self._strike("stuck", bool(still[k]), "overload", f"servo {self.ids[k]} reads the same place while its goal moved {away[k]:.2f} rad: blocked, or its encoder is stuck")

    def _weigh(self, phase):
        """Are the load readings true, and does the arm really stand still? Three signs, none of which needs a reading of force:

        lag     a position servo pushes in proportion to how far it is behind its goal. If the lag says much more than the load reading, the
                reading is dead, too small or stuck, and no load stop would work. The lag counts only as far as no goal of the last 0.4 s explains it
        same    no load changes in its last digit while the arm moves
        jump    while every goal rests, a load changes at once: something pushes, or an encoder froze and its joint runs away. Not in the
                phase "hold", when people put their hands on the arm"""
        r = self.reading
        if not r.fresh:
            return
        t, q, load = self.clock(), r.q[TAG], r.load[TAG]
        self.past.append((t, np.clip(self.goal[:6] + self.trim, *self.span)))
        while len(self.past) > 4 and t - self.past[0][0] > .4:
            self.past.pop(0)
        goals = np.array([g for _, g in self.past])
        lo, hi = goals.min(0), goals.max(0)
        self.lags = [*self.lags[-2:], (self.stiff * (np.where(q < lo, lo - q, 0.) - np.where(q > hi, q - hi, 0.)), load)]
        claim, says = np.mean(self.lags, axis=0)
        less = np.abs(claim) - np.sign(claim) * says
        k = int(np.argmax(less))
        self._strike("lying", len(self.lags) == 3 and less[k] > self.limits.lying, "overload",
                     f"servo {self.ids[k]} is as far behind its goal as at load {claim[k]:+.2f} but reports {says[k]:+.2f}: its load reading is not to be trusted")
        now = np.r_[load, r.jaw_load[TAG]], np.r_[q, self._joint7(self.raw)]
        if self.was is None or not np.array_equal(now[0], self.was[0]):
            self.still = 0
        else:
            self.still += bool(np.abs(now[1] - self.was[1]).max() > 2.5 / 651.9)
        self.was = now
        if self.still >= self.limits.same:
            self.fail("overload", f"no load reading has changed in {self.still} readings while the arm moved: they are stuck")
        if t - self.rests < .3 or phase == "hold":
            self.calm = []
            return
        self.calm.append(load)
        if len(self.calm) < 11:
            return
        base = np.array(self.calm[:-3])
        off = np.abs(np.mean(self.calm[-3:], axis=0) - base.mean(0))
        over = off / np.maximum(self.jump, 6. * base.std(0) * np.sqrt(1. / 3. + 1. / len(base)))
        k = int(np.argmax(over))
        self._strike("jump", over[k] > 1., "overload", f"the load of servo {self.ids[k]} changed by {off[k]:.2f} while the arm stood still: something pushes, or its encoder is stuck and it runs")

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
        still = now - self.pushing > .4 and speed < .05 * most / dt      # a slow jaw is not a stopped one: with a late servo it would stay slow
        touching = still or abs(self.reading.jaw_load[TAG]) >= .5 * effort / self.jaw_full + .05    # 0.05: friction, a guess
        # A moving jaw trails its goal, so the goal may lead by more until it touches: by 0.4 of full scale, which is what a hard
        # rim then meets at first. A late servo closes slowly this way, but no harder.
        lead = max(effort, 0. if touching else .4 * self.jaw_full) / self.jaw_kp
        return min(max(g, q) + most, q + lead, m.joint[-1])

    def _joint7(self, ticks):
        return float(ticks_to_rad(ticks[6], self.mapping[6]))

    def _write(self, goal):
        ticks = [int(rad_to_ticks(v, m)) for v, m in zip(goal, self.mapping)]
        self.link.write_targets([{"id": i, "ticks": t} for i, t in zip(self.ids, ticks)])
        self.sent = ticks
        self.writes += 1

    def _strike(self, what, bad, reason, detail, bad_counts=BAD, most=None):
        """most: how many bad readings in a row stop the arm."""
        self.strikes[what] = n = max(0, self.strikes.get(what, 0) + (bad_counts if bad else -GOOD))
        if bad and n >= bad_counts * (most or self.limits.strikes):
            self.fail(reason, detail)

    def _read(self, first=False):
        a = self.clock()
        got = {s["id"]: s for s in self.link.read_state(self.ids)}
        b = self.clock()
        # Heat and load of whoever answered, also when another servo is silent.
        temp = np.array([float(np.nan if (x := got.get(i, {}).get("temperature")) is None else x) for i in self.ids])
        cold = [i for i, x in zip(self.ids, temp) if x < self.limits.min_temp_c]
        self._strike("thermometer", bool(cold), "overtemp", f"servos {cold} say they are colder than {self.limits.min_temp_c:.0f} C: no thermometer works there, and heat would go unnoticed")
        temp = np.nan_to_num(temp)
        load = np.array([m["sign"] * (got.get(i, {}).get("load") or 0.) for i, m in zip(self.ids, self.mapping)])
        hot, hard = int(np.argmax(temp)), int(np.argmax(np.abs(load)))
        self._strike("temperature", temp[hot] >= self.limits.max_temp_c, "overtemp", f"servo {self.ids[hot]} at {temp[hot]:.0f} C")
        self._strike("load", abs(load[hard]) >= self.limits.max_load, "overload", f"servo {self.ids[hard]} at load {load[hard]:+.2f}")
        power = [s["voltage"] for s in got.values() if s.get("voltage") is not None]
        self._strike("volts", bool(power) and min(power) < self.limits.min_volts, "low_voltage", f"supply at {min(power, default=0.):.1f} V: check the power supply and its plug")
        want = dict(torque=self.state == "enabled", **{k: BRIDGE[k] for k in ("limit", "acceleration", "speed")})
        for i, s in got.items():                    # each servo by itself: in the driver's short reading only one of them says what it holds
            if want.keys() & s.keys():
                lost = [f"{k} {s[k]} instead of {v}" for k, v in want.items() if k in s and abs(s[k] - v) > 1e-6]
                self._strike(f"settings {i}", bool(lost), "servo_restart", f"servo {i} has {', '.join(lost)}: it restarted, or another program wrote to it")
        whole = all(i in got and got[i].get("load") is not None and got[i].get("temperature") is not None for i in self.ids)
        self.missing = 0 if whole else self.missing + 1
        silent = [i for i in self.ids if i not in got or got[i].get("load") is None or got[i].get("temperature") is None]
        if first and not whole:
            self.fail("lost_messages", f"servos {silent} do not answer, or not in full")
        self._strike("silent", not whole, "lost_messages", f"servos {silent} silent, {self.missing} readings in a row and others before", bad_counts=BAD - 1, most=self.limits.lost)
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
        if problem is None and not self.jaw_map.joint[0] - .2 <= q[6] <= self.jaw_map.joint[-1] + .2:
            problem = f"jaw joint at {q[6]:.2f} rad, outside its travel"
        self._strike("limits", self.state == "enabled" and problem is not None, "joint_limit", f"reading: {problem}")
        return out


def record_spec(robot):
    """What a log needs to be read again without this code: joints, limits and the tick mapping."""
    s = robot.spec
    return dict(name=s.name, period_s=s.period_s, joints=[dict(name=j.name, lower=j.lower, upper=j.upper, effort=j.effort) for j in s.arms[TAG]],
                jaw=dict(max_open_m=s.jaws[TAG].max_open, joint=list(robot.jaw_map.joint)[::8] + [robot.jaw_map.joint[-1]],
                         open_m=list(robot.jaw_map.opening)[::8] + [robot.jaw_map.opening[-1]]), mapping=robot.mapping)
