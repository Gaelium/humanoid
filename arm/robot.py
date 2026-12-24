"""The AM-ARM200, real or mock, behind ``rig.api.Robot``.

One cycle of ``step``: check the command, move the goals towards it no faster than the speed cap, send, wait
out the period, read all seven servos, check the reading. Any failure latches a stop: torque off is asked for
once and nothing is sent after that. No code here reconnects.

Some faults say nothing by themselves: an encoder that stands still while its joint runs away, a load reading that is dead, too small or stuck.
So every goal that rests trembles a little and the reading has to follow (_shake, _moves), and the load that a servo reports is compared with how
far it is behind its goal (_weigh). How soon that notices them, and how often it stops a good arm: arm/watch.py and arm/results/watch.json.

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
HIGH = 2.               # how much worse a tremble of the fingertips up and down is than one sideways
CUT_POWER = "*** STOPPED, TORQUE MAY STILL BE ON. Owner: switch the arm's power off now. ***"
TAG = "a"
WAYS = np.array([[1. if n >> k & 1 else -1. for k in range(6)] for n in range(32)])     # every combination of directions of six joints, but for turning all round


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
    push: tuple = (.4, .25)     # share of full scale (large servos, small ones) from which that lead no longer grows; the arm's own weight asks for .35 and .15 at most
    touch: tuple = (.4, .18)    # the same over a whole swing, from which nothing trembles: the fingers stand on something
    behind: tuple = (.35, .06)  # rad a joint may trail a moving goal, and one that has rested for 0.6 s
    behind_jaw: float = .25     # rad servo 7 may miss a resting opening by
    stuck: tuple = (.06, .2)    # rad and s that a goal may run ahead of a reading that does not change at all. Good mock arms came to .021, late ones to .057
    lying: float = .2           # share of full scale by which a servo's lag may say more than its load reading does. Good mock arms came to .13
    same: int = 20              # readings, all loads unchanged to the last digit while the arm moves
    halved: tuple = (.06, .10, .35)     # share of full scale (large servos, small ones), and of what the lag says, by which the load reading of a resting joint may fall short of it
    shake: tuple = (.012, .022, .12)    # rad, rad, rad/s: a goal that rests goes to and fro by at least and at most so much, see _shake. Zero switches it off
    frozen: tuple = (2.2, .45, .9)      # a joint's reading may then stand still for so many times the longest that it did before, but between so many and so many s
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
        self.halved = np.array([limits.halved[K.servos()[n] < 5.] for n in K.JOINTS])
        self.push, self.touch = (np.array([x[K.servos()[n] < 5.] for n in K.JOINTS]) for x in (limits.push, limits.touch))
        self.asleep, self.slept = asleep if clock is time.monotonic else lambda: 0., 0.
        self.key_at = self.reading = None
        self.sent = self.raw = None                 # ticks of the last write and read, in servo order
        self.writes = 0
        self.strikes = {}
        self.missing = 0
        self.trim = np.zeros(6)
        self.off = []                               # lately, by how much the readings missed the command
        self.jaw_seen, self.pushing, self.grip_at = [], 0., None        # grip_at: since when the jaw has pushed against something
        self.span = np.array([[getattr(j, k) for j in self.spec.arms[TAG]] for k in ("lower", "upper")])
        self.seen = None                            # per joint: reading when it last changed, goal then, time since when the goal is away from it
        self.past, self.lags, self.calm = [], [], []
        self.was, self.still = None, 0
        self.shook = np.zeros(6)                    # rad, on top of the goals now
        self.wave, self.gate, self.way, self.tip_goes = 0., np.zeros(6), np.zeros(6), 0.
        self.felt, self.follows, self.stood = None, np.zeros(6, int), np.zeros(6)      # per joint: last reading that differed, how often it has in this rest, and for how long it has not
        self.longest, self.proved = np.zeros(6), np.zeros(6, int)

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
        self.rests = [(self.at, self.goal[:6].copy())]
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
            # A position servo sags under load. While the command rests, trim the goals until the reading is there: of a joint that trembles, the mean over one whole
            # swing, and more slowly. A joint that pushes harder than the arm's own weight ever asks stands against something, and is not to push more.
            off, swing = self.asked - self.reading.q[TAG], 4. * self.limits.shake[0] / self.limits.shake[2]
            self.off = [x for x in self.off if now - x[0] < swing] + [(now, off)]
            mean = 1.5 * np.mean([x for _, x in self.off], axis=0) if now - self.off[0][0] > .8 * swing else np.zeros(6)
            mean[np.abs(mean) < 1.5 * .0015] = 0.               # near enough: a joint with friction would hunt for ever
            self.trim = np.clip(self.trim + min(dt, .1) * np.where(np.abs(self.reading.load[TAG]) > self.push, 0., np.where(self.gate > 0., mean, 4. * off)), -self.limits.trim, self.limits.trim)
        else:
            self.off = []
        self.asked = np.array(command.q[TAG], dtype=float)
        self.goal[6] = self._jaw(grip, min(dt, .1))
        self._shake(now, min(dt, .1), command.phase)
        try:
            self.put = np.clip(self.goal[:6] + self.trim + self.shook, *self.span)
            self._write(np.r_[self.put, self.goal[6]])
            self.at = now
            self.moved[np.abs(self.goal - was) > 1e-4] = now
            self.sleep(max(0., self.spec.period_s - (self.clock() - now)))
            self.reading = self._read()
        except LinkError as e:
            self.fail(e.reason, e.detail)
        if self.key_at is not None:
            self.fail("owner_key", "stop key")
        self._awake()
        self._follow(grip.force_N is None)
        self._weigh()
        return self.reading

    def _shake(self, now, dt, phase):
        """A joint whose goal rests shows nothing of an encoder that froze, and then its servo runs away with it. So every goal that has rested for 0.4 s goes to and
        fro a little, and the reading has to follow (_moves). Not in a phase that begins with "+", which listens to the loads. The joints swing together,
        each in the direction and as far as leaves the fingertips where they are, above all in height (_still_tip). That is chosen when the first of them begins,
        and again when others have joined or left and it is no longer good. It goes on while the jaw grips, although that turns a standing plate a little: without
        it an encoder that froze then was noticed up to 2.8 s later, and the fingertip came up to 433 mm away instead of 138 (30 faults each, two mock arms)."""
        least, _, rate = self.limits.shake
        if not least:
            return
        self.rests = [x for x in self.rests if now - x[0] < .4] + [(now, self.goal[:6].copy())]
        still = np.ptp([g for _, g in self.rests], axis=0) < .015 if now - self.rests[0][0] > .3 and phase[:1] != "+" else np.zeros(6, bool)
        if self.calm:                               # not while the fingers stand on something. The mean of a whole swing says so
            still &= (np.abs(np.mean([c[1] for c in self.calm[-10:]], axis=0)) < self.touch).all()
        after = self.wave + .5 * rate * dt / least
        if not self.gate.any() or int(after) > int(self.wave):          # the swing passes its middle
            q, dx = self.reading.q[TAG], self.spec.notes["finger"][1]

            def tip(x):
                p, R = self.kin[TAG].fk(x)
                return p + dx * R[:, 0]
            J = np.array([tip(q + d) - tip(q) for d in 1e-4 * np.eye(6)]).T / 1e-4 * [[1.], [1.], [HIGH]] * still
            if not self.gate.any() or np.linalg.norm(J @ self.way) > 1.5 * self.tip_goes + 3e-4:
                new, self.tip_goes = self._still_tip(J)
                self.stood[new * self.way <= 0.] = 0.                   # half a swing twice: that joint stands still for longer
                self.way = new
        self.wave = after if self.gate.any() else 0.
        self.gate = np.clip(self.gate + np.where(still, 1., -1.) * dt / .1, 0., 1.)
        self.shook = 2. / np.pi * np.arcsin(np.sin(np.pi * self.wave)) * self.gate * self.way

    def _still_tip(self, J):
        """-> how far each joint swings, with its sign, so that the fingertips move least, and by how much they still do: least squares between the two bounds, by
        small steps downhill, for every combination of directions."""
        least, most, _ = self.limits.shake
        A, a = WAYS[:, None, :] * J, np.full(WAYS.shape, least)
        step = 1. / max(np.linalg.norm(J, 2) ** 2, 1e-9)
        for _ in range(60):
            a = np.clip(a - step * np.einsum("nji,nj->ni", A, np.einsum("nji,ni->nj", A, a)), least, most)
        far = np.linalg.norm(np.einsum("nji,ni->nj", A, a), axis=1)
        k = int(np.argmin(far))
        return WAYS[k] * a[k], float(far[k])

    def _moves(self, dt):
        """Does every joint that is shaken follow? Whether a real servo follows so small a goal is not known, and one that does not must not make the arm fall. So
        a joint is watched from the moment it has followed three times in this rest, and, with more patience, if it has done so ten times in earlier ones."""
        q, on = self.reading.q[TAG], self.gate >= 1.
        self.felt = q.copy() if self.felt is None else self.felt
        went = np.abs(q - self.felt) > 2.5 / 651.9
        self.felt[went] = q[went]
        self.longest = np.where(went & on & (self.follows > 0), np.maximum(self.longest, self.stood), self.longest)
        self.follows, self.proved = np.where(on, self.follows + went, 0), self.proved + (on & went)
        self.stood = np.where(went | ~on, 0., self.stood + dt)
        times, least, most = self.limits.frozen
        late = self.stood > np.where(self.follows >= 3, np.maximum(np.clip(times * self.longest, least, most), 4. * dt), np.where(self.proved >= 10, most, np.inf))
        if late.any():
            self.fail("overload", f"servo {self.ids[int(np.argmax(late))]} reads the same place while its goal goes to and fro: held fast, or its encoder is stuck")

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

    def _weigh(self):
        """Are the load readings true? A position servo pushes in proportion to how far it is behind its goal, so the lag says what the load must be. If it says much
        more than the load reading, that is dead, too small or stuck, and no load stop would work. Three signs:

        moving  the lag counts only as far as no goal of the last 0.4 s explains it
        resting the mean lag of the last 20 readings against the mean load, weighted so that the shaking cancels out: less is enough
        same    no load changes in its last digit while the arm moves"""
        r = self.reading
        if not r.fresh:
            return
        t, q, load = self.clock(), r.q[TAG], r.load[TAG]
        self._moves(t - self.past[-1][0] if self.past else 0.)
        self.past.append((t, self.put))
        while len(self.past) > 4 and t - self.past[0][0] > .4:
            self.past.pop(0)
        goals = np.array([g for _, g in self.past])
        lo, hi = goals.min(0), goals.max(0)
        self.lags = [*self.lags[-2:], (self.stiff * (np.where(q < lo, lo - q, 0.) - np.where(q > hi, q - hi, 0.)), load)]
        claim, says = np.median(self.lags, axis=0)      # of three, so that one bad byte counts for nothing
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
        self.calm = [*self.calm[-27:], (self.stiff * (self.put - q), load, self.goal[:6].copy(), self.way * self.gate, self.trim.copy())]
        if len(self.calm) < 28:
            return
        claim, says = np.tensordot(np.hanning(22)[1:-1] / 10.5, [c[:2] for c in self.calm[-20:]], 1)
        less = np.abs(claim) - np.sign(claim) * says
        # A joint that has just begun to swing, or turned its swing round, says nothing yet: a late servo is still busy with the goals before.
        # So does one whose goal is still being trimmed.
        calm = (np.ptp([c[2] for c in self.calm], axis=0) < .002) & (np.ptp([c[3] for c in self.calm[-24:]], axis=0) == 0.) & (np.ptp([c[4] for c in self.calm[-24:]], axis=0) < .002)
        over = np.where(calm, less / np.maximum(self.halved, self.limits.halved[2] * np.abs(claim)), 0.)
        k = int(np.argmax(over))
        self._strike("resting", over[k] > 1., "overload", f"servo {self.ids[k]} rests as far behind its goal as at load {claim[k]:+.2f} but reports {says[k]:+.2f}: its load reading is not to be trusted")

    def _jaw(self, grip, dt):
        """Next goal of servo 7. An opening is a position. A force is a position servo pushed past the contact:
        once the load shows contact, no further than force / gain."""
        q, g, m = self._joint7(self.raw), self.goal[6], self.jaw_map
        most = self.spec.jaws[TAG].max_speed * dt / m.slope(q)
        now = self.clock()
        if grip.force_N is None:
            self.jaw_seen, self.pushing, self.grip_at = [], now, None
            return g + float(np.clip(m.to_joint(grip.open_m) - g, -most, most))
        effort = grip.force_N * m.slope(q)
        self.jaw_seen = [(t, x) for t, x in self.jaw_seen if now - t < .35] + [(now, q)]
        span, speed = now - self.jaw_seen[0][0], 0.
        if span > .1:
            speed = max(0., q - self.jaw_seen[0][1]) / span
        still = now - self.pushing > .4 and speed < .05 * most / dt      # a slow jaw is not a stopped one: with a late servo it would stay slow
        touching = still or abs(self.reading.jaw_load[TAG]) >= .5 * effort / self.jaw_full + .05    # 0.05: friction, a guess
        self.grip_at = (now if self.grip_at is None else self.grip_at) if touching else None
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
