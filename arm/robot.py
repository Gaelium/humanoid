"""The AM-ARM200, real or mock, behind ``rig.api.Robot``.

One cycle of ``step``: check the command, move the goals towards it no faster than the speed cap, send, wait
out the period, read all seven servos, check the reading. Any failure latches a stop: torque off is asked for
once and nothing is sent after that. No code here reconnects.

One cycle lasts Limits.period_s, from one reading to the next, or longer if the servos answer more slowly than that. Whatever a rule watches
over time it counts in seconds, and where the trembling matters in whole swings of it, never in readings (round 3 counted 20 readings, and at 27 ms
per cycle that stopped 48 of 60 good tries). What the servos really need is measured at the first connection (_time_reads), and outside the
range that the simulated tries covered torque stays off.

Some faults say nothing by themselves: an encoder that stands still while its joint runs away, a load reading that is dead or stuck.
So every goal that rests trembles a little and the reading has to follow (_shake, _moves), no reading may stand still for more than a few seconds whatever the reason (_numb), and the load that a
servo reports is compared with how far it is behind its goal (_weigh). How soon that notices them, and how often it stops a good arm: arm/watch.py and arm/results/watch.json.
A load reading of the wrong size is looked for once, before the motion (arm.run.Held).

RULES says what each rule does. Danger cuts the torque, and the arm falls. Mere doubt about a reading that no servo needs to keep its place
makes the arm hold still where it is, with every other rule still on, until the owner has a hand under it and presses a key.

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
from .link import BRIDGE, DUTY, LinkError

FADE = dict(silent=3.)   # a bad reading counts for the time since the one before; good ones take back a third of theirs if a servo was silent, else a quarter. So
                        # a fault that shows in only every second, third or (servo silent: not) fourth reading adds up and stops too
RULES = {               # rule: (what it does, reason in the record, why that)
    "load": ("cut", "overload", "a servo pushes harder than any part of a try needs"),
    "temperature": ("cut", "overtemp", "a hot servo loses its strength and then its magnets"),
    "volts": ("cut", "low_voltage", "on a sagging supply the servos restart one after the other, and the arm falls in a way that nobody chose"),
    "silent": ("cut", "lost_messages", "nobody knows what that servo does, nor whether it hears"),
    "settings": ("cut", "servo_restart", "it has no torque, or has forgotten its torque limit and its speed limit"),
    "limits": ("cut", "joint_limit", "a joint is where no plan goes: it runs away, or its encoder has come loose"),
    "follow": ("cut", "overload", "a joint is blocked, limp, or driven away by a loose encoder"),
    "stuck": ("cut", "overload", "its encoder may have frozen, and then its servo runs away with it"),
    "frozen": ("cut", "overload", "the same, seen while the goal only trembles, or by how long the reading has not changed"),
    "command": ("cut", "joint_limit", "the program asks for something impossible, so its next command cannot be trusted either"),
    "late": ("cut", "deadman", "the program or the computer has lost the arm"),
    "key": ("cut", "owner_key", "the owner wants it"),
    "lying": ("hold", "bad_reading", "a load reading far too small. The servos hold their places without it, and holding still takes the push away"),
    "same": ("hold", "bad_reading", "a load reading that never changes. The same"),
    "weighed": ("hold", "bad_reading", "a load reading of the wrong size at the weighing. The same"),
    "thermometer": ("hold", "bad_reading", "no thermometer works there. The arm is cool enough to hold still for the minutes until a hand is there, and the other six still tell their heat"),
}
FLICKER = 2.5 / 651.9   # rad, two and a half ticks: the last digit of a resting encoder flickers
SWUNG = 4.5 / 651.9     # and by so much a reading must change before it counts as having followed the trembling: an encoder that stands still and flickers by 2 ticks to either side never does
BESIDE_S = .004         # that a cycle needs besides the reading: sending the goals, and thinking
HIGH = 2.               # how much worse a tremble of the fingertips up and down is than one sideways
CUT_POWER = "*** STOPPED, TORQUE MAY STILL BE ON. Owner: switch the arm's power off now. ***"
TAG = "a"
WAYS = np.array([[1. if n >> k & 1 else -1. for k in range(6)] for n in range(32)])     # every combination of directions of six joints, but for turning all round


@dataclass(frozen=True)
class Limits:
    max_load: float = .5        # of full scale, joints and jaw; must stay under the bridge's 0.6 torque limit
    max_temp_c: float = 60.     # bridge: 65
    period_s: float = .040      # s from one reading to the next, if the servos answer in time. The real driver needs 3 to 24 ms per reading at 0.05 to 2 ms per answer
                                # (servos in memory), and bimanual-fold's logs say 11 to 45: so most cables can keep this, and no healthy arm was stopped near it
    cycle_s: tuple = (.036, .066)       # what the simulated tries covered; outside no torque
    strikes: int = 2            # so many bad readings at least, one bad byte must not stop the arm,
    strike_s: float = .07       # and s that they stand for. See FADE
    min_temp_c: float = 5.      # a servo in a room is warmer. One that says less has no thermometer, and its heat would go unnoticed
    slack: float = .03          # rad beyond the planning limits that a reading may show
    late_s: float = .35         # our own dead-man: a controller that thinks longer than this has lost the arm
    lost: tuple = (3, .15)      # the same two for a servo that is missing
    max_speed: float = .8       # rad/s of the goals, under the 0.86 that the bridge allows a servo. The plans peak at 0.7
    trim: float = .02           # rad the goals may lead the command to make up for sag; bounds the push into a table
    push: tuple = (.4, .25)     # share of full scale (large servos, small ones) from which that lead no longer grows; the arm's own weight asks for .35 and .15 at most
    touch: tuple = (.4, .18)    # the same over a whole swing, from which nothing trembles: the fingers stand on something
    behind: tuple = (.35, .06)  # rad a joint may trail a moving goal, and one that has rested for 0.6 s
    behind_jaw: float = .25     # rad servo 7 may miss a resting opening by
    stuck: tuple = (.06, .2)    # rad and s that a goal may run ahead of a reading that does not change at all. Good mock arms came to .021, late ones to .057
    lying: float = .2           # share of full scale by which a servo's lag may say more than its load reading does. Good mock arms came to .13
    same: tuple = (.9, 1.5, .06)        # s in which the arm moved and no load changed in its last digit; s for one joint alone, if its lag speaks of at least that share of full scale
    shake: tuple = (.012, .022, .12)    # rad, rad, rad/s: a goal that rests goes to and fro by at least and at most so much, see _shake. Zero switches it off
    grows: tuple = (1.42, .10, .6)      # a joint that stands still while its goal trembles gets a trembling so many times as wide, again and again, until the servo gives so much of its full voltage at the turning points, and
    #   so many times the share of full scale that the arm's weight asks of it on top: friction grows with what the gears carry. What servos really have of both: arm/results/shake.json
    widest: float = .052        # rad to either side, 3 degrees: no joint ever trembles further, however soft its servo
    still: tuple = (.45, .15, .6)       # s that it may stand still before that: at least the first, or half a swing and the second; and at the widest the third, or half a swing and .2, before it counts as stuck
    frozen: tuple = (2.2, .45, .9)      # a joint's reading may then stand still for so many times the longest that it did before, but between so many and so many s
    proven: tuple = (.2, .5, .8)        # s for which it must have gone along before that counts: in this rest, or, for the second of those numbers, in all of them. Once it has gone along for the third in this rest, with
    #   every swing, it gets no wider trembling any more when it stops: friction is no excuse then, and an encoder that froze was noticed only after up to 2.4 s that way
    numb: tuple = (.8, 2.5, 4.)  # s for which the reading of a joint that has followed before may stand still in all, see _numb: before its goal trembles although another joint pushes hard; before the torque goes; the same
    #   in the phase "hold", where a hand may be at the arm and arm.run.Held.leans warns first. While the arm waits in doubt it is the second: shorter than arm.run.CHECK_S, so before anybody is asked to come
    lone: float = 1.            # s that a joint may stand still at the widest trembling, whatever it did before, once the other five have gone along: healthy ones came to .56 with twice the friction and P 16. Before, an encoder that
    #   froze in the first two seconds had until arm.run.LET_GO_S, and its servo drove the arm away meanwhile
    alike: tuple = (1.6, .3, .012, .05, 1.1)        # s, share, rad, rad, times: how a reading must go along with its goal over the last so many s, see _alike
    away: tuple = (.10, 1.6, .007, .5, .4, .3)  # share, times, rad, s, s, share: a joint that has not gone to and fro yet, pushes by so much more than so many times what the arm's weight asks of it, and whose number
    #   runs so far away from its goal within so many s against that push, for so long, and in the slower half of that time at least so great a share as in the faster one: the number creeps by itself, see _away
    slept_s: float = .2         # that the computer may have slept while the arm had torque
    min_volts: float = 9.5      # of a 12 V supply; the bridge's own limit
    start_rad: float = .10      # the arm must be this close to where the program starts
    roll: float = 2.1           # rad, 120 degrees: how far the wrist roll is ever asked to turn to either side. The built arm gives it no stop, and the jaw's cable goes with it. No try needs more than 1.92: of 9 spoon tries that
    #   the planner once turned round by up to 2.99, all go the other way round now, with .67 at the most


def asleep():
    """Grows by the time that this computer sleeps: one of the two clocks goes on then, the other stands still."""
    return time.clock_gettime(time.CLOCK_BOOTTIME) - time.clock_gettime(time.CLOCK_MONOTONIC)


def spec_for(config, limits=Limits()):
    full = K.servos()
    lower, upper = K.span(config.profile).T
    lower[5], upper[5] = max(lower[5], -limits.roll), min(upper[5], limits.roll)
    joints = tuple(api.Joint(n, r, "rad", float(a), float(b), limits.max_speed, full[n], True)
                   for n, r, a, b in zip(K.JOINTS, K.ROLES, lower, upper))
    return api.RobotSpec(
        name=f"am-arm200-{config.jaw}", source=config.source, arms={TAG: joints},
        jaws={TAG: api.Jaw(.048 if config.jaw == "parallel48" else .080, 15., .04)}, period_s=limits.period_s, stale_s=limits.late_s,
        max_load=limits.max_load, max_temp_c=limits.max_temp_c,
        notes=dict(one_sided_jaw=True, finger=K.FINGER[config.jaw], closed_m=max(0., K.jaw_map(config.jaw).opening[-1]), start_rad=limits.start_rad,
                   calibrated=bool(config.profile.get("calibrated"))))


class ArmRobot(api.Robot):
    """``link``: arm.link.Link. ``kinematics``: arm.kin.ArmKinematics of the fitted jaw. ``hold``: for the real arm,
    called before torque goes off at the end of a finished program; it keeps the arm holding until the owner has a
    hand on it. Without it nobody is there: an arm in doubt then waits for ``comes`` seconds instead of a key.
    ``listener``: the log, which also wants what happens while the arm waits."""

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
        self.trims = True                           # False if the controller itself makes up for sag (arm.player, option "level"): its goals then lie off its plan on purpose, and a trim towards them would undo that
        self.state, self.why, self.stopped_at, self.told_at = "disconnected", None, None, None
        m, act = kinematics.model, [kinematics.model.actuator(n).id for n in K.JOINTS]
        self.stiff = np.array([m.actuator_gainprm[a, 0] / full_ for a, full_ in zip(act, (K.servos()[n] for n in K.JOINTS))])    # load per rad of lag, by the model until the servos have told their P values (_loops)
        self.loop, self.dead = None, np.zeros(6)    # servo: P, D, I and both dead zones in ticks; the wider dead zone in rad
        self.least, self.widest, self.wider, self.pending = np.full(6, limits.shake[0]), np.zeros(6), np.zeros(6, bool), np.zeros(6, bool)      # rad that each joint swings at least now, and may at most; has it been
        #   given more since it last moved, and is more on its way to it?
        self.soft = np.ones(7)                      # servos that push half as hard for the same way lag twice as far behind, and what they may lag and lead grows with that. Never less than for P 32
        self.span_of_swing, self.swung, self.whole = None, np.zeros(6), np.zeros(6, bool)        # lowest and highest reading since the last whole swing; how far the reading went in that one; did the joint tremble all through it?
        self.push, self.touch = (np.array([x[K.servos()[n] < 5.] for n in K.JOINTS]) for x in (limits.push, limits.touch))
        self.asleep, self.slept = asleep if clock is time.monotonic else lambda: 0., 0.
        self.key_at = self.reading = None
        self.sent = self.raw = None                 # ticks of the last write and read, in servo order
        self.writes = 0
        self.strikes = {}                           # rule: [bad readings, s that they stand for]
        self.missing, self.apart = 0, limits.period_s       # apart: s between the last two readings
        self.took, self.got, self.cycle = [], None, None     # s that the last readings took, when the last one was there, what the servos need
        self.beats = []                             # s of every cycle with torque
        self.doubt = self.rule = self.held_at = self.off_at = self.listener = None       # rule: the name in RULES that spoke. off_at: when torque went off, by the bridge's word if it says so
        self.comes = None if hold else 3.
        self.trim = np.zeros(6)
        self.squeezed = False                       # did servo 7 have a force to give in the last cycle, and no place?
        self.off = []                               # lately, by how much the readings missed the command
        self.jaw_seen, self.pushing, self.grip_at = [], 0., None        # grip_at: since when the jaw has pushed against something
        self.span = np.array([[getattr(j, k) for j in self.spec.arms[TAG]] for k in ("lower", "upper")])
        self.seen = self.blind = None               # per joint: reading when it last changed, goal then, time since when the goal is away from it, time of that change
        self.past, self.lags, self.lately = [], [], []        # goals of the last 0.4 s; what lag and load said, for the median; lag and load over the last swing
        self.same = None                            # per servo: its load, its place when it last had moved, when that was, and s for which it has moved since that load
        self.shook = np.zeros(6)                    # rad, on top of the goals now
        self.wave, self.gate, self.way, self.tip_goes = 0., np.zeros(6), np.zeros(6), 0.
        self.swing, self.turned = 4. * limits.shake[0] / limits.shake[2] if limits.shake[0] else .4, None        # s of the last whole swing, when it was at its top
        self.felt, self.followed, self.stood = None, np.zeros(6), np.zeros(6)       # per joint: lowest and highest reading since it last went along, s for which it has gone along in this rest, and s for which it has not
        self.longest, self.proved, self.gone, self.runs = np.zeros(6), np.zeros(6), np.zeros((2, 6)), np.zeros(6)      # gone: s for which it went along upwards, and downwards
        self.numb, self.phase = np.zeros(6), ""     # per joint: s for which the reading has not gone along with its goal, whatever trembled. What the arm is doing
        self.trail, self.unlike = [], np.zeros(6, bool)      # goals and readings of the last seconds; whose reading changes, but not as its goal does?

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
        self._loops({s["id"]: s.get("loop") for s in found})
        first = self.config.profile.get("calibrated") is not True       # before the joint check there is nothing to compare with, and no torque either
        moved = [] if first or self.config.source == "mock" and not any(j.get("homingOffsetRef") is not None for j in self.config.profile["joints"]) else setup.moved_zeros(self.config.profile, self.offsets)
        if moved:
            self.fail("internal", "the calibration no longer holds: " + "; ".join(moved))
        self.state = "idle"
        self._time_reads()

    def _loops(self, loop):
        """How hard does a servo push for every bit that it is off? It works that out from the P value in its memory, and reports it as its load. The factory writes 32, the software of the arm's kit 16. Nothing here changes it."""
        silent = [i for i in self.ids if not loop.get(i) or not loop[i][0] > 0.]
        if silent:
            self.fail("lost_messages", f"servos {silent} do not say how hard they hold their places (P value, registers 21 to 27)")
        self.loop = {i: tuple(loop[i]) for i in self.ids}
        per_rad = DUTY * np.array([self.loop[i][0] for i in self.ids])
        self.soft = np.maximum(1., 32. / np.array([self.loop[i][0] for i in self.ids]))
        self.stiff, self.dead, self.jaw_kp = per_rad[:6], np.array([max(self.loop[i][3:5]) for i in self.ids[:6]]) / 651.9, per_rad[6] * self.jaw_full

    def _time_reads(self, n=20):
        """Torque off: how long do these servos, this cable and adapter take for one reading, and so what will a cycle last? Writes nothing: a goal may wake a servo."""
        took = []
        for _ in range(n):
            self.look()
            took.append(self.took[-1])
        read = float(np.median(took))
        self.cycle = dict(read_ms=round(1e3 * read, 1), longest_read_ms=round(1e3 * max(took), 1), cycle_ms=round(1e3 * max(self.limits.period_s, read + BESIDE_S), 1), readings=n)

    def beat_ms(self):
        """Median, 99th percentile and longest of the cycles so far"""
        return [round(1e3 * float(np.quantile(self.beats, q)), 1) for q in (.5, .99, 1.)] if self.beats else None

    def swing_s(self):
        """One whole swing of the trembling: the last one, or a guess before there was one"""
        return self.swing

    def enable(self):
        if self.state != "idle":
            raise api.Stopped(*(self.why or ("internal", f"enable from {self.state}")))
        setup.guard_motion(self.config)
        least, most = (1e3 * x for x in self.limits.cycle_s)
        if not least <= self.cycle["cycle_ms"] <= most:
            self.fail("internal", f"torque stays off: one round of the program would last {self.cycle['cycle_ms']:.0f} ms, because the servos take {self.cycle['read_ms']:.0f} ms to answer, and it was only "
                                  f"tried with {least:.0f} to {most:.0f} ms. Often the USB adapter holds every answer back. Show the agent this sentence")
        while any(n for n, _ in self.strikes.values()):         # one more look clears a bad byte, or stops here with torque still off
            self.sleep(self.limits.period_s)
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
        self.seen, self.blind = (self.goal.copy(), self.goal.copy(), np.full(7, self.at), np.full(7, self.at)), np.zeros(7, bool)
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
            self._cut()
            cut = True
        except LinkError as e:
            cut = False if e.refused else None
            detail = f"{detail}; torque off: {e}" if detail else f"torque off: {e}"
        self.why, self.told_at = (reason, detail, cut), self.clock()
        if cut is not True:
            self.tell(CUT_POWER)

    def _cut(self):
        """Asks for torque off. The bridge says when that really happened, on the clock of this machine: before our question, if it had cut by itself or for the key."""
        off, now = self.link.request("estop").get("torqueOffAt"), self.clock()
        self.off_at = off if isinstance(off, float) and now - 60. < off <= now else now

    def keep_cutting(self, seconds, pause=.1):
        """After a stop that could not confirm torque off: go on asking for it, nothing else. -> confirmed or not.
        ``why`` keeps what was known at the stop."""
        end = self.clock() + seconds
        cut = self.why[2] is True
        while not cut and self.clock() < end:
            try:
                self._cut()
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
        """Torque off, and out of the loop."""
        if self.doubt and self.held_at is not None:
            if reason == "owner_key":               # the key that the arm was waiting for
                reason, detail = self.doubt
            elif detail != self.doubt[1]:
                detail = f"{detail}, while the arm held still because {self.doubt[1]}"
        self.stop(reason, detail)
        raise api.Stopped(*self.why)

    def trip(self, rule, detail):
        """A rule has seen enough. Without torque nothing can fall, so then it always ends here."""
        does, reason, _ = RULES[rule]
        if does == "cut" and rule != "key" or not self.doubt:
            self.rule = rule
        if does == "cut" or self.state != "enabled":
            self.fail(reason, detail)
        self.doubt = self.doubt or (reason, detail)

    def wait_for_hand(self, rule=None, detail=""):
        """Mere doubt: the goals freeze where the joints are, the jaw's too, so nothing pushes any more and what it holds may slip out. The arm keeps its torque and
        trembles on, and every rule that means danger still cuts. Any key lets go. Never returns."""
        if rule:
            self.trip(rule, detail)
        r, self.held_at = self.reading, self.clock()
        self.goal = np.r_[r.q[TAG], self._joint7(self.raw)]
        self.asked, self.off = self.goal[:6].copy(), []
        self.moved[:] = self.held_at
        still = api.Command(t=r.t, q={TAG: self.asked.copy()}, jaw={TAG: api.Grip(float(np.clip(r.jaw[TAG], 0., self.spec.jaws[TAG].max_open)))}, phase="holding still")
        log = self.listener
        if log:
            log.reading(r)
            log.event(r.t, "holding still", reason=self.doubt[0], detail=self.doubt[1])
        self.tell(f"\a*** THE ARM HOLDS STILL AND WAITS FOR YOU: {self.doubt[1]}.\n    It keeps its torque. Take hold of it from the side, carry its weight, then press any key: the torque goes off and it falls into your hand. "
                  "What the jaw held may slip out. If anything looks wrong, switch the power off instead. ***")
        while True:
            if self.comes is not None and self.clock() - self.held_at > self.comes:
                self.fail(*self.doubt)
            still.t = self.reading.t
            if log:
                log.command(still)
            self._cycle(still)
            if log:
                log.reading(self.reading)

    # --- the cycle ---------------------------------------------------------------------------
    def step(self, command):
        self._cycle(command)
        if self.doubt:
            self.wait_for_hand()
        return self.reading

    def _cycle(self, command):
        if self.state != "enabled":
            raise api.Stopped(*(self.why or ("internal", "not enabled")))
        now = self.clock()
        dt = now - self.at
        if self.key_at is not None:
            self.trip("key", "stop key")
        if dt > self.limits.late_s:
            self.trip("late", f"no command for {dt:.2f} s")
        self._awake()
        problem = api.limit_problem(self.spec, command.q)
        if problem:
            self.trip("command", "command: " + problem)
        grip, jaw = command.jaw[TAG], self.spec.jaws[TAG]
        if not (-.001 <= grip.open_m <= jaw.max_open + .001) or (grip.force_N is not None and not 0. < grip.force_N <= jaw.max_force):
            self.trip("command", f"command: jaw {grip}")
        most, was = self.limits.max_speed * min(dt, .1), self.goal.copy()
        self.goal[:6] += np.clip(command.q[TAG] - self.goal[:6], -most, most)
        if self.held_at is not None:
            self.trim[:] = 0.                       # it leans on the load readings, which are in doubt
        elif self.trims and grip.force_N is None and self.reading.fresh and np.abs(command.q[TAG] - self.asked).max() < .005 * dt:
            # A position servo sags under load. While the command rests, trim the goals until the reading is there: of a joint that trembles, the mean over one whole
            # swing, and more slowly. A joint that pushes harder than the arm's own weight ever asks stands against something, and is not to push more.
            off, swing = self.asked - self.reading.q[TAG], self.swing_s()
            self.off = [x for x in self.off if now - x[0] < swing - .25 * dt] + [(now, off)]
            mean = 1.5 * np.mean([x for _, x in self.off], axis=0) if now - self.off[0][0] > .8 * swing else np.zeros(6)
            mean[np.abs(mean) < 1.5 * .0015] = 0.               # near enough: a joint with friction would hunt for ever
            self.trim = np.clip(self.trim + min(dt, .1) * np.where(np.abs(self.reading.load[TAG]) > self.push, 0., np.where(self.gate > 0., mean, 4. * off)), -self.limits.trim * self.soft[:6], self.limits.trim * self.soft[:6])
        else:
            self.off = []
        self.asked = np.array(command.q[TAG], dtype=float)
        self.goal[6] = self._jaw(grip, min(dt, .1))
        self.phase = command.phase
        self._shake(now, min(dt, .1), command.phase)
        try:
            self.put = np.clip(self.goal[:6] + self.trim + self.shook, *self.span)
            self._write(np.r_[self.put, self.goal[6]])
            self.at = now
            self.moved[np.abs(self.goal - was) > 1e-4] = now
            self.sleep(max(0., self.got + self.spec.period_s - float(np.median(self.took)) - self.clock()))      # so that the next reading is there one period after the last
            self.reading = self._read()
        except LinkError as e:
            self.fail(e.reason, e.detail)
        if self.key_at is not None:
            self.trip("key", "stop key")
        self._awake()
        self._follow(grip.force_N is None)
        self._weigh()

    def _shake(self, now, dt, phase):
        """A joint whose goal rests shows nothing of an encoder that froze, and then its servo runs away with it. So every goal that has rested for 0.4 s goes to and
        fro a little, and the reading has to follow (_moves). Not in a phase that begins with "+", which listens to the loads. The joints swing together,
        each in the direction and as far as leaves the fingertips where they are, above all in height (_still_tip). That is chosen when the first of them begins,
        and again when others have joined or left and it is no longer good. It goes on while the jaw grips, although that turns a standing plate a little: without
        it an encoder that froze then was noticed up to 2.8 s later, and the fingertip came up to 433 mm away instead of 138 (30 faults each, two mock arms)."""
        least, most, rate = self.limits.shake
        if not least:
            return
        swing = 4. * least / rate * np.sqrt(max(1., np.abs(self.way).max() / most))        # a wide trembling takes longer, but goes faster too
        self.rests = [x for x in self.rests if now - x[0] < .4] + [(now, self.goal[:6].copy())]
        still = np.ptp([g for _, g in self.rests], axis=0) < .015 if now - self.rests[0][0] > .3 and phase[:1] != "+" else np.zeros(6, bool)
        hard = np.abs(self.leaning()) >= self.touch
        if hard.any():                              # not while the fingers stand on something. But a joint that has shown no sign of life meanwhile is asked for one, again and again (_numb)
            still &= ~hard & (self.numb > self.limits.numb[0]) & (self.proved >= self.limits.proven[1])
        after = self.wave + 2. * dt / swing
        top = np.floor(self.wave + .5) + .5         # where it turns next. It gets there and no further, whatever the cycle: so a slow loop trembles as widely as a fast one, and a swing is a whole number of cycles
        if after >= top - 1e-9:
            after = top
            if int(np.floor(top)) % 2 == 0:
                self.swing = now - self.turned if self.turned is not None and .3 < now - self.turned < 1.3 else self.swing
                self.turned = now
                if self.span_of_swing is not None:
                    self.swung, whole = np.where(self.whole, np.ptp(self.span_of_swing, axis=0), 0.), self.whole & (self.gate >= 1.) & ~self.pending
                    big = whole & (self.swung > 2. * most) & (self.least > least) & (self.stood < .2)       # it had grown, and now the joint swings further than the first trembling ever moves one: back by a step. Not one that
                    #   stands still at this moment: a new swing gives it new time, and an encoder that froze just then was noticed only after 1.5 s, or not at all, because its servo pushed so hard by then that nothing trembled any more
                    self.least[big] = np.maximum(least, self.least[big] / self.limits.grows[0])
                    small = whole & (self.swung > SWUNG) & (self.swung < 2. * SWUNG) & (np.abs(self.way) < .95 * self.widest) & (self.limits.grows[0] > 1.)      # it hardly follows: up by a step, before friction stops it altogether
                    self.least[small] = self._wider()[small]
                    self.pending |= big | small
                self.span_of_swing, self.whole = None, self.gate >= 1.
        if not self.gate.any() or int(after) > int(self.wave):          # the swing passes its middle
            q, dx = self.reading.q[TAG], self.spec.notes["finger"][1]

            def tip(x):
                p, R = self.kin[TAG].fk(x)
                return p + dx * R[:, 0]
            J = np.array([tip(q + d) - tip(q) for d in 1e-4 * np.eye(6)]).T / 1e-4 * [[1.], [1.], [HIGH]] * still
            if not self.gate.any() or self.pending.any() or np.linalg.norm(J @ self.way) > 1.5 * self.tip_goes + 3e-4:
                _, base, more = self.limits.grows
                self.widest = np.maximum(1.5 * least, np.minimum(self.limits.widest, (base + more * np.abs(self.kin[TAG].gravity(q)) / [j.effort for j in self.spec.arms[TAG]]) / self.stiff + self.dead))
                self.least = np.minimum(self.least, self.widest)
                new, self.tip_goes = self._still_tip(J)
                grown = self.pending & (np.abs(new) > 1.1 * np.abs(self.way))
                self.stood[self.pending], self.pending[:] = 0., False
                self.followed[grown], self.longest[grown] = 0., 0.      # nor does how it followed a smaller one
                turned = new * self.way <= 0.
                self.stood[turned], self.followed[turned] = 0., 0.      # half a swing twice, and then the way through its friction and play again: that joint stands still for longer than ever before
                self.followed[np.abs(new) < .9 * np.abs(self.way)] = 0.  # a smaller swing: how long it stood still in the larger one says nothing about this one
                self.way = new
        self.wave = after if self.gate.any() else 0.
        self.gate = np.clip(self.gate + np.where(still, 1., -1.) * dt / .1, 0., 1.)
        self.shook = 2. / np.pi * np.arcsin(np.sin(np.pi * self.wave)) * self.gate * self.way

    def _wider(self, steps=1):
        """The next step of the trembling, joint by joint, or the one after it"""
        a = self.limits.grows[0] ** steps * np.abs(self.way)
        return np.where(1.2 * a > self.widest, self.widest, a)

    def _still_tip(self, J):
        """-> how far each joint swings, with its sign, so that the fingertips move least, and by how much they still do: least squares between the two bounds, by
        small steps downhill, for every combination of directions."""
        least, most = self.least, np.maximum(self.limits.shake[1], self.least)
        A, a = WAYS[:, None, :] * J, np.tile(least, (len(WAYS), 1))
        step = 1. / max(np.linalg.norm(J, 2) ** 2, 1e-9)
        for _ in range(60):
            a = np.clip(a - step * np.einsum("nji,nj->ni", A, np.einsum("nji,ni->nj", A, a)), least, most)
        far = np.linalg.norm(np.einsum("nji,ni->nj", A, a), axis=1)
        k = int(np.argmin(far))
        return WAYS[k] * a[k], float(far[k])

    def _moves(self, dt):
        """Does every joint that is shaken follow? Whether a real servo follows so small a goal is not known, and one that does not must not make the arm fall. So
        a joint is watched once it has gone along for Limits.proven[0] seconds of this rest, and, with more patience, if it has done so for longer in earlier ones. By what
        others have measured (arm/results/shake.json) a healthy one often cannot follow the first trembling: friction and play in the gears take all of it. So a joint that stands
        still first gets a wider one, step by step (Limits.grows), and counts as stuck only once the widest has not moved it either."""
        q, on = self.reading.q[TAG], self.gate >= 1.
        self.felt = np.array([q, q]) if self.felt is None else self.felt
        self.felt = np.array([np.minimum(self.felt[0], q), np.maximum(self.felt[1], q)])
        self._alike(q)
        went = np.ptp(self.felt, axis=0) > SWUNG
        self.span_of_swing = np.array([q, q]) if self.span_of_swing is None else np.array([np.minimum(self.span_of_swing[0], q), np.maximum(self.span_of_swing[1], q)])
        up = q >= self.felt[1]
        self.felt[:, went] = q[went]
        went &= ~self.unlike                        # last digits that jump, or a number that creeps, are no sign of life
        self.wider[went] = False
        self._numb(went, dt)
        self._away(dt)
        self.longest = np.where(went & on & (self.followed > 0.), np.maximum(self.longest, self.stood), self.longest)
        along = np.where(went & on, np.minimum(self.stood + dt, .1), 0.)
        self.followed = np.where(on, self.followed + along, 0.)
        self.gone += np.array([along * up, along * ~up])
        self.proved = np.minimum(self.gone.sum(0), 3. * self.gone.min(0))          # to and fro: a reading that only drifts away proves nothing
        self.stood = np.where(went | ~on, 0., self.stood + dt)
        half = .5 * self.swing_s()
        first, beside, last = self.limits.still
        full = (np.abs(self.way) >= .95 * self.widest) | (self.limits.grows[0] <= 1.)
        steady = (self.followed >= self.limits.proven[2]) & (self.longest <= half + .12) & (self.swung > 2. * SWUNG)       # with every swing, and well. One that hardly follows is held back by friction, and may stop for that alone
        grow = on & ~self.pending & ~full & ~steady & (self.stood > max(first, half + beside, 4. * dt))
        self.least[grow] = np.where(self.proved >= self.limits.proven[1], self._wider(2), self._wider())[grow]     # one that had followed before gets two steps at once: if its encoder froze, its servo is on its way
        self.pending |= grow                        # it gets that when the swing next passes its middle (_shake)
        self.wider |= grow
        times, least, most = self.limits.frozen
        least = max(least, half + .2)
        may = np.where(self.followed >= self.limits.proven[0], np.clip(times * self.longest, least, max(least, most)), np.where(self.proved >= self.limits.proven[1], max(least, most), np.inf))
        may = np.where(self.wider & np.isfinite(may), np.minimum(may, max(last, half + .2)), may)
        lives = self.proved >= self.limits.proven[1]
        may = np.where(lives.sum() - lives >= 5, np.minimum(may, max(self.limits.lone, half + .2)), may)        # never mind whether it has followed before: the other five do, and no hand at the arm holds one joint alone
        late = ~self.pending & (full | steady | ~on) & (self.stood > np.maximum(may, 4. * dt))      # in seconds, but never on fewer than four readings
        if late.any():
            self.trip("frozen", f"servo {self.ids[int(np.argmax(late))]} reads the same place while its goal goes to and fro: held fast, or its encoder is stuck")

    def _alike(self, q):
        """Does a reading move WITH its goal, or does it only move? The last digits of an encoder that froze may jump by 3 or 4 ticks, or its number creeps, and either passes for a joint that lives. So the goals of the last
        Limits.alike[0] seconds are laid over the readings, 0 to 0.24 s earlier, because servos answer late. Of a goal that trembles, the best of these must explain at least so great a share of how the reading went to and
        fro beside its straight line; of one that travels, or trembles widely, the reading must have gone at least that share of the way. A goal that rests says nothing: then the last answer stands. A stiff joint may go to and fro much later than
        its goal, or be carried along by its neighbours. But it goes smoothly, where last digits jump from one reading to the next; so only a reading that jumps, or hardly leaves its line, is said to be unlike its goal."""
        span, share, small, far, jumps = self.limits.alike
        t = self.clock()
        self.trail = [x for x in self.trail if t - x[0] < span + .3] + [(t, self.put, q)]
        when = np.array([x[0] for x in self.trail])
        now = when > t - span
        if t - when[0] < span or now.sum() < 8:
            return
        put, read = np.array([x[1] for x in self.trail]), np.array([x[2] for x in self.trail])[now]
        s = when[now] - when[now].mean()
        flat = lambda x: x - x.mean(0) - s[:, None] * (s @ x) / (s @ s)
        best, way = np.full(6, -1.), np.full(6, -1.)
        y, y0 = flat(read), read - read.mean(0)
        for late in np.arange(0., .25, .04):
            goal = np.array([np.interp(when[now] - late, when, g) for g in put.T]).T
            x, x0 = flat(goal), goal - goal.mean(0)
            along = (x * y).sum(0)
            best = np.maximum(best, np.sign(along) * along ** 2 / np.maximum((x * x).sum(0) * (y * y).sum(0), 1e-15))
            way = np.maximum(way, (x0 * y0).sum(0) / np.maximum((x0 * x0).sum(0), 1e-15))
        travels, trembles = np.ptp(put[now], axis=0) > far, np.ptp(flat(put[now]), axis=0) > small
        rough = ((np.diff(y, axis=0) ** 2).sum(0) > jumps * (y * y).sum(0)) | (np.ptp(y, axis=0) < SWUNG)
        self.unlike = np.where(travels, (way < share) & rough, np.where(trembles, (best < share) & rough, self.unlike))

    def leaning(self):
        """How hard every joint pushes: the mean of its load over a whole swing, as a share of full scale"""
        return np.mean([x[2] for x in self.lately], axis=0) if self.lately else np.zeros(6)

    def _numb(self, went, dt):
        """No number stands still for longer than Limits.numb, in any stage and whatever the reason. _moves finds an encoder that froze only while its goal trembles. But the servo of such a joint soon pushes so hard that
        nothing on the arm trembles any more (Limits.touch), and then neither that encoder nor any other was watched until some goal went far away: in simulation for up to 34 s, while a wrist turned round and round (separate
        check of 26 December 2026). So _shake asks every joint for a sign of life in time, unless that joint pushes hard itself, and here the torque goes if none comes. Healthy joints show one much sooner. Both are counted:
        arm/results/shake.json (stages) and good.json (stands_s). In a phase that begins with "+" nothing may tremble, so its seconds count only for a joint that pushes hard itself."""
        self.numb = np.where(went, 0., self.numb + dt * ((self.phase[:1] != "+") | (np.abs(self.leaning()) >= self.touch)))
        over = np.where(self.proved >= self.limits.proven[1], self.numb, 0.)
        k = int(np.argmax(over))
        if over[k] > self.limits.numb[2 if self.phase == "hold" else 1]:
            self.trip("frozen", f"servo {self.ids[k]} has " + ("changed its reading, but not gone along with its goal," if self.unlike[k] else "read the same place") + f" for {over[k]:.1f} s and reports load {self.leaning()[k]:+.2f}: held fast, or its encoder is stuck")

    def _away(self, dt):
        """An encoder whose number creeps away by itself, always the same way, never goes to and fro, so nothing above ever takes it for alive. But until 27 December 2026 the torque went only once the number was .06 rad beside its goal
        (Limits.behind), and by then its servo had turned the arm away by up to 593 mm of the fingertip. Such a servo pushes against the number, harder and harder, while the number runs on the other way. The arm's weight explains a push
        only up to what it weighs, and a joint that is merely stiff stands still. A hand that pushes the arm off its place looks much the same, but it seldom pushes so evenly: with it on the arm for 1 to 12 s, 36 healthy starts were stopped 12 times before, 20 times by this rule without
        its last number and 13 times with it. With a creeping number the fingertip came more than 200 mm away in 105 of 216 starts before and in 18 now (arms 113401 to 113418, both P values)."""
        share, times, far, span, lasts, even = self.limits.away
        when = np.array([x[0] for x in self.trail])
        t = when[-1]
        if t - when[0] < span + .1:
            self.runs = np.zeros(6)
            return
        read, push = np.array([x[2] for x in self.trail]), self.leaning()
        parts = [(when >= a) & (when < b) for a, b in ((t - span - .02, t - span + .1), (t - .5 * span - .06, t - .5 * span + .06), (t - .12, np.inf))]
        if not all(x.any() for x in parts):         # readings are missing
            return
        then, half, here = (read[x].mean(0) for x in parts)
        moved, first, second = here - then, half - then, here - half
        may = (np.abs(moved) > far) & (self.proved < self.limits.proven[1]) & (np.minimum(first * np.sign(moved), second * np.sign(moved)) > even * np.maximum(np.abs(first), np.abs(second)))
        if not may.any():
            self.runs = np.zeros(6)
            return
        weight = times * self.kin[TAG].gravity(self.reading.q[TAG]) / np.array([j.effort for j in self.spec.arms[TAG]])
        over = np.maximum(0., push - np.maximum(weight, 0.) - share) - np.maximum(0., np.minimum(weight, 0.) - share - push)
        self.runs = np.where(may & (over * moved < 0.), self.runs + dt, 0.)
        k = int(np.argmax(self.runs))
        if self.runs[k] >= lasts and self.reading.fresh:
            self.trip("frozen", f"the number of servo {self.ids[k]} runs away from its goal, {abs(moved[k]):.3f} rad in {span} s, although it pushes the other way with load {push[k]:+.2f}: its encoder is broken, or somebody pushes the arm")

    def _awake(self):
        gap = self.asleep() - self.slept
        if gap > self.limits.slept_s:
            self.trip("late", f"this computer slept for {gap:.0f} s while the arm had torque")

    def _follow(self, opening):
        """Independent of the load reading: a joint that does not follow is blocked, deaf or limp, and one whose reading does not change
        at all while its goal goes away has lost its encoder and may be running. opening: servo 7 has a place to go to, no force."""
        if not self.reading.fresh:
            return
        t, q = self.clock(), np.r_[self.reading.q[TAG], self._joint7(self.raw)]
        gap, rest = np.abs(self.goal - q), t - self.moved > .6
        wide = np.maximum(0., np.abs(self.way) - self.limits.shake[1])         # a trembling that had to grow swings by so much more round its goal
        over = gap / np.r_[np.where(rest[:6], self.limits.behind[1] * self.soft[:6] + wide, self.limits.behind[0]), self.limits.behind_jaw if opening and rest[6] else np.inf]
        k = int(np.argmax(over))
        self._strike("follow", over[k] > 1., f"servo {self.ids[k]} stays {gap[k]:.2f} rad behind its goal")
        was, goal, since, last = self.seen
        if opening and self.squeezed:
            goal[6] = q[6]                          # the jaw had pushed by leading its goal. The way back to where it stands is no way that it ought to have gone
        self.squeezed = not opening
        changed = np.abs(q - was) > FLICKER
        was[changed], goal[changed], last[changed] = q[changed], self.goal[changed], t
        away = np.abs(self.goal - goal)
        since[changed | (away < .02)] = t
        self.blind = (t - last > .07) & (away > .006)           # its place has not changed although its goal went on
        still = (away > self.limits.stuck[0] * self.soft) & (t - since > self.limits.stuck[1]) & np.r_[np.ones(6, bool), opening]
        k = int(np.argmax(still))
        self._strike("stuck", bool(still[k]), f"servo {self.ids[k]} reads the same place while its goal moved {away[k]:.2f} rad: blocked, or its encoder is stuck")

    def _weigh(self):
        """Are the load readings alive? A position servo pushes in proportion to how far it is behind its goal, so the lag says what the load must be. Two signs that a
        load reading is dead or stuck, and then no load stop would work:

        lying   the lag asks for much more than the load reading says. It counts only as far as no goal of the last 0.4 s explains it. A joint whose place does
                not change either has lost its encoder, and that is danger
        same    no load changes in its last digit while the arm moves, or that of one joint does not although its lag says that it carries something

        One that is too small all along shows in neither. Looking for that while the arm moves stopped good arms (24 December 2026), so arm.run.Held weighs the arm once before the motion."""
        r = self.reading
        if not r.fresh:
            return
        t, dt, q, load = self.clock(), self.apart, r.q[TAG], r.load[TAG]
        self._moves(dt)
        self.past.append((t, self.put))
        while len(self.past) > 4 and t - self.past[0][0] > .4:
            self.past.pop(0)
        goals = np.array([g for _, g in self.past])
        lo, hi = goals.min(0), goals.max(0)
        new = (t, self.stiff * (np.where(q < lo, lo - q, 0.) - np.where(q > hi, q - hi, 0.)), load)
        self.lags = [x for n, x in enumerate(self.lags) if t - x[0] < .1 or n >= len(self.lags) - 2] + [new]
        claim, says = (np.median([x[k] for x in self.lags], axis=0) for k in (1, 2))       # of 0.1 s and at least three, so that one bad byte counts for nothing
        less = np.abs(claim) - np.sign(claim) * says
        k = int(np.argmax(less))
        bad = len(self.lags) >= 3 and less[k] > self.limits.lying
        self._strike("stuck far", bool(bad and self.blind[k]), f"servo {self.ids[k]} reads the same place while its goal goes away from it: blocked, or its encoder is stuck")
        self._strike("lying", bool(bad and not self.blind[k]), f"servo {self.ids[k]} is as far behind its goal as at load {claim[k]:+.2f} but reports {says[k]:+.2f}: its load reading is not to be trusted")
        self.lately = [x for x in self.lately if t - x[0] < self.swing_s() - .25 * dt] + [(t, self.stiff * (self.put - q), load)]
        loads, places = np.r_[load, r.jaw_load[TAG]], np.r_[q, self._joint7(self.raw)]
        if self.same is None:
            self.same = loads, places.copy(), np.full(7, -np.inf), np.zeros(8)
        was, at, went, moved = self.same
        far = np.abs(places - at) > FLICKER
        at[far], went[far] = places[far], t
        now = t - went < .15                        # the joints that move
        moved += dt * np.r_[now, now.any()]
        moved[np.r_[loads != was, (loads != was).any()]] = 0.
        self.same = loads, at, went, moved
        every, one, share = self.limits.same
        if moved[7] >= every:
            self.trip("same", f"no load reading has changed for {moved[7]:.1f} s while the arm moved: they are stuck")
        alone = (moved[:6] >= one) & (np.abs(np.mean([x[1] for x in self.lately], axis=0)) >= share)
        if alone.any():
            k = int(np.argmax(alone))
            self.trip("same", f"the load reading of servo {self.ids[k]} has not changed for {moved[k]:.1f} s while it moved and carried weight: it is dead or stuck")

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

    def _strike(self, what, bad, detail):
        """One reading for or against a rule of RULES, named by the first word of ``what``. Counted in the time that readings stand for, see FADE."""
        rule = what.split()[0]
        least, enough = self.limits.lost if rule == "silent" else (self.limits.strikes, self.limits.strike_s)
        (n, s), dt = self.strikes.get(what, (0, 0.)), min(self.apart, .1)
        n, s = (n + 1, s + dt) if bad else (n, s - dt / FADE.get(rule, 4.))
        self.strikes[what] = (n, s) if s > 1e-9 else (0, 0.)
        if bad and n >= least and s >= enough:
            self.trip(rule, detail)

    def _read(self, first=False):
        a = self.clock()
        got = {s["id"]: s for s in self.link.read_state(self.ids)}
        b = self.clock()
        self.took, self.apart, self.got = [*self.took[-4:], b - a], self.limits.period_s if self.got is None else b - self.got, b
        if self.state == "enabled":
            self.beats.append(self.apart)
        # Heat and load of whoever answered, also when another servo is silent.
        temp = np.array([float(np.nan if (x := got.get(i, {}).get("temperature")) is None else x) for i in self.ids])
        cold = [i for i, x in zip(self.ids, temp) if x < self.limits.min_temp_c]
        self._strike("thermometer", bool(cold), f"servos {cold} say they are colder than {self.limits.min_temp_c:.0f} C: no thermometer works there, and heat would go unnoticed")
        temp = np.nan_to_num(temp)
        load = np.array([m["sign"] * (got.get(i, {}).get("load") or 0.) for i, m in zip(self.ids, self.mapping)])
        hot, hard = int(np.argmax(temp)), int(np.argmax(np.abs(load)))
        self._strike("temperature", temp[hot] >= self.limits.max_temp_c, f"servo {self.ids[hot]} at {temp[hot]:.0f} C")
        self._strike("load", abs(load[hard]) >= self.limits.max_load, f"servo {self.ids[hard]} at load {load[hard]:+.2f}")
        power = [s["voltage"] for s in got.values() if s.get("voltage") is not None]
        self._strike("volts", bool(power) and min(power) < self.limits.min_volts, f"supply at {min(power, default=0.):.1f} V: check the power supply and its plug")
        want = dict(torque=self.state == "enabled", **{k: BRIDGE[k] for k in ("limit", "acceleration", "speed")})
        for i, s in got.items():                    # each servo by itself: in the driver's short reading only one of them says what it holds
            if want.keys() & s.keys():
                lost = [f"{k} {s[k]} instead of {v}" for k, v in want.items() if k in s and abs(s[k] - v) > 1e-6]
                self._strike(f"settings {i}", bool(lost), f"servo {i} has {', '.join(lost)}: it restarted, or another program wrote to it")
        whole = all(i in got and got[i].get("load") is not None and got[i].get("temperature") is not None for i in self.ids)
        self.missing = 0 if whole else self.missing + 1
        silent = [i for i in self.ids if i not in got or got[i].get("load") is None or got[i].get("temperature") is None]
        if first and not whole:
            self.fail("lost_messages", f"servos {silent} do not answer, or not in full")
        self._strike("silent", not whole, f"servos {silent} silent, {self.missing} readings in a row and others before")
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
        self._strike("limits", self.state == "enabled" and problem is not None, f"reading: {problem}")
        return out


def record_spec(robot):
    """What a log needs to be read again without this code: joints, limits and the tick mapping."""
    s = robot.spec
    return dict(name=s.name, period_s=s.period_s, joints=[dict(name=j.name, lower=j.lower, upper=j.upper, effort=j.effort) for j in s.arms[TAG]],
                jaw=dict(max_open_m=s.jaws[TAG].max_open, joint=list(robot.jaw_map.joint)[::8] + [robot.jaw_map.joint[-1]],
                         open_m=list(robot.jaw_map.opening)[::8] + [robot.jaw_map.opening[-1]]), mapping=robot.mapping)
