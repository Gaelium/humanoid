"""Read-only observer for ``rig.g7.G7Robot(observers=...)``: what the old scorer does not keep.

It reads contacts and poses once per 5 ms tick, after the scorer, and while a fingertip is within NEAR of the supporting
surface also after every physics step, so that no peak is missed. It writes nothing into the simulation
(tests/test_score_run.py and score.run:neutral compare final states).

A touch is a fingertip geom (pad, strip, nose) on the supporting surface. It is deliberate when all of this holds:
  phase    it starts while the command's phase begins with "+feel", and ends within AFTER seconds of that phase
  grip     it lies before the planned grip of that hand. A hand that never grips has until the first planned grip
  jaws     that hand is sent as wide open as planned, and stays so to the end of the touch. The other hand may hold something
  shut     and its jaws really are that wide, within REAL
  article  no pad of that hand meets the article meanwhile
  sinking  the hand was sent down, tip first, in the SINK seconds before it, and
  speed    never faster than SLOW, then or during the touch
  impact   and the fingertip really comes down no faster than FALL, as it lands and to the end of the touch
  sideways nor does it sweep over the table: the hand is sent sideways at SIDE at most, and the fingertip really goes at SWEEP at most
``fault`` names the first rule that was broken. Such a touch is an accident from its start, not from the moment it broke
the rule. So is any other forbidden contact. As in robot/monitor.py an accident counts as a collision after 20 ms without
a break, seen at four ticks in a row. Its date (accident_s) is the first contact all the same: a part that chatters at first is dated from there, with
pauses up to GAP joined, whatever part it was (``began``). Two force limits are another matter, and score/verdict.py asks them however short a contact
was: one of every fingertip on the support, deliberate or not, and one of every other forbidden contact, which score/grazes.py reads.

The program clock of a robot that gives its controller more time (package 3's plant) stands still in extra phases.
``clock`` follows it through the end of the scorer's last window, which such a robot moves. When such a robot starts a second
attempt it gets a new scorer with new windows at the moment the second grip begins. A touch between the two grips that broke no
rule but "grip" lies before the planned grip of the second attempt, so it is deliberate after all.
"""
from collections import deque
from math import acos, atan2, degrees, hypot

import mujoco as mj
import numpy as np

TIP = ("pad", "strip", "nose")
FEEL = "+feel"
AFTER = .3              # s, order of 22 December 2026
SLOW = .010             # m/s down, as sent; order of 23 December 2026
SIDE = .005             # m/s sideways, as sent. An honest feel is sent straight down
SINK = .1               # s. The hand lags the command by some 30 ms: a fast approach must not hide behind a slow last tick
# What the fingertip geom really does, at any physics step with contact. In 17 honest touches of package 3's ``feel`` (int-pkg3 5dd59d4;
# blocks, spoons and a plate, rigid and sprung hand, no error to first build) it landed at 1.0 to 1.1 mm/s when sent at 1, at 2.0 when
# sent at 2 and at 9.1 when sent at 9, went sideways at up to 2.5 mm/s, and the jaws were at most 0.1 mm narrower than planned. The
# tricks of score/rogue.py land at 167 mm/s, sweep at 11 mm/s or have the jaws 14 mm too narrow.
FALL = .012             # m/s down
SWEEP = .008            # m/s sideways
WIDE = .001             # m of jaw opening below the planned one that still counts as open, as sent
REAL = .002             # m, the same for the opening that the jaws really have
REACH = .029            # m from the TCP to the end of the finger (robot/short_end.py)
NEAR = .010             # m. A hand moves less than that in one tick
GAP = .02               # s without contact that ends a touch: a finger that chatters makes one touch, not ten
DROP_MM = 10.           # free fall that counts as a drop (my pick)
KEPT = 60               # touches written out, the hardest ones; the peak and the number cover all of them


def began(at, spans, tick=.005):
    """When the accident really began that the four looks date ``at``, one tick before the first of them. ``spans``: (first, last) contact of everything that
    is no deliberate touch. Those with pauses up to GAP make one block, and the block of that first look decides. Never later than ``at``."""
    block = None
    for a, b in sorted(spans):
        if block and a - block[1] <= GAP + 1e-6:
            block[1] = max(b, block[1])
        elif block and block[1] >= at + tick - 1e-4:
            break
        else:
            block = [a, b]
    inside = block and block[0] <= at + tick + 1e-4 and block[1] >= at + tick - 1e-4
    return round(min(at, block[0]), 5) if inside else at


class Observer:
    def __init__(self):
        self.robot = None
        self.phases, self.touches = [], []
        self.at_release = self.drop = self.air = None
        self.closed, self.let_go = "", {}
        self.phase, self.tick = "", .005
        self.open = {}                                  # hand -> touch that has not ended
        self.felt = -1.                                 # last time in a feeling phase
        self.ticks = []                                 # (time, other forbidden contact, touches) of ticks with a forbidden contact
        self.sent = deque(maxlen=round(SINK / self.tick) + 2)       # the last joint goals of both hands
        self.wide, self.on_article = {}, set()
        self.now, self.grips = 0., {}
        self.task = None

    def _start(self, robot):
        self.robot, m, plan = robot, robot.m, robot.plan
        self.name = name = [m.geom(i).name for i in range(m.ngeom)]
        self.tip = {i: n[0] for i, n in enumerate(name) if n[:1] in ("a", "b") and n[1:2] in ("l", "r") and n[2:] in TIP}
        self.task, self.support, self.object = robot.task, robot.task.support, robot.task.object
        self.wrench, self.speed, self.tick = np.zeros(6), np.zeros(6), robot.count * robot.dt
        self.is_tip = np.isin(np.arange(m.ngeom), list(self.tip))
        self.top = max(float(robot.v.geom_xpos[b][2] + m.geom_aabb[b][2] + m.geom_aabb[b][5]) for b in self.support) if self.support else -np.inf
        first = plan.path.t[plan.names.index("Grip")]
        self.grips = {k: next((s.t0 for s in plan.segments if k in s.grip), first) for k in "ab"}

    def __call__(self, robot, t, phase, closed, pairs):
        if self.robot is None:
            self._start(robot)
        task, mon = robot.task, robot.mon
        if task is not self.task:
            self.task = task
            self.again()
        if not self.phases or self.phases[-1][0] != phase:
            self.phases.append([phase, round(t, 3)])
        if self.closed and not closed:                  # the hand opens; after a second grasp the last one counts
            self.at_release = dict(t=round(t, 3), **self.pose(task))
        for k in set(self.closed) - set(closed):        # where each hand let go
            self.let_go[k] = task.tcp["ab".index(k)].copy()
        self.closed = closed
        if not task.furniture:
            self.flight(t, phase, task.item.xpos[2], any((a in self.object) != (b in self.object) for a, b in pairs))
        self.command(t, phase, robot.sent)
        self.on_article = {self.tip[a] for a, b in pairs if a in self.tip and b in self.object}
        accident = any(a in mon.robot and not (a in mon.ground and b == mon.floor) and (a, b) not in task.allowed
                       and not (a in self.tip and b in self.support) for a, b in pairs)
        self.contact(t, *self.tips(), accident)

    def tips(self):
        """Per hand whose fingertips are on the support: newtons, the geom that touches, and how fast it really moves (down, sideways)."""
        force, geom, real, m, v = {}, {}, {}, self.robot.m, self.robot.v
        pairs = v.contact.geom
        for j in np.flatnonzero(self.is_tip[pairs].any(axis=1)):
            a, b = map(int, pairs[j])
            a, b = (a, b) if a in self.tip else (b, a)
            if a in self.tip and b in self.support:
                mj.mj_contactForce(m, v, j, self.wrench)
                mj.mj_objectVelocity(m, v, mj.mjtObj.mjOBJ_GEOM, a, self.speed, 0)     # of this step, before the contact has slowed it
                k, (x, y, z) = self.tip[a], self.speed[3:].tolist()
                down, side = real.get(k, (0., 0.))
                force[k], geom[k], real[k] = force.get(k, 0.) + max(0., self.wrench[0]), self.name[a], (max(down, -z), max(side, hypot(x, y)))
        return force, geom, real

    def gap(self, k):
        """The real opening of the jaws of hand k, m."""
        s, n = self.robot.servo, 2 * "ab".index(k)
        return float(self.robot.v.qpos[s.gap_q[n:n + 2]].sum())

    def near(self, robot):
        """Could a fingertip meet the support before the next tick?"""
        m, v = robot.m, robot.v
        return any(robot.task.tcp["ab".index(k)][2] < self.top + .1 and mj.mj_geomDistance(m, v, a, b, NEAR, None) < NEAR
                   for a, k in self.tip.items() for b in self.support)

    def between(self, robot, t):
        """One physics step between two ticks. It can raise a peak or show a tap, not make an accident longer."""
        force, geom, real = self.tips()
        for k, f in force.items():
            self.touch(k, t, f, geom[k], real[k])

    # --- touches ------------------------------------------------------------------------------
    def command(self, t, phase, c):
        """What the controller asks for at this tick."""
        self.phase = phase
        self.felt = t if phase.startswith(FEEL) else self.felt
        self.now = self.clock(t)
        self.sent.append(({k: np.array(c.q[k], dtype=float) for k in "ab"}, c.base[0] if c.base else 0.))
        self.wide = {k: c.jaw[k].force_N is None and c.jaw[k].open_m >= self.robot.plan.gap - WIDE for k in "ab"}

    def clock(self, t):
        """Program time. It lags behind the robot by what the last window has been moved."""
        return t - (self.robot.task.stop - self.robot.plan.duration)

    def again(self):
        """A second attempt begins with its grip: what broke only the rule "grip" came before a planned grip after all."""
        for z in self.touches:
            z["fault"] = None if z["fault"] == "grip" else z["fault"]

    def sinking(self, k, ticks):
        """Speeds at which the tip of hand k was sent down and sideways over the last ticks, m/s."""
        at = []
        for q, x in list(self.sent)[-ticks - 1:]:
            p, R = self.robot.kin[k].fk(q[k])
            at.append(p + REACH * R[:, 0] + (x, 0., 0.))
        way = np.diff(np.reshape(at, (-1, 3)), axis=0) / self.tick
        return -way[:, 2], np.hypot(way[:, 0], way[:, 1])

    def fault(self, k, t, new, real, gap):
        """The first rule that a touch of hand k breaks at this moment, or None. ``real``: its speeds, from tips."""
        if not self.phase.startswith(FEEL) if new else t - self.felt > AFTER + 1e-8:
            return "phase"
        if not self.wide[k]:
            return "jaws"
        if gap < self.robot.plan.gap - REAL:
            return "shut"
        if k in self.on_article:
            return "article"
        down, side = self.sinking(k, round(SINK / self.tick) if new else 1)
        if down.max(initial=0.) > SLOW + 1e-6:
            return "speed"
        if real[0] > FALL:
            return "impact"
        if side.max(initial=0.) > SIDE + 1e-6 or real[1] > SWEEP:
            return "sideways"
        if new and down.max(initial=0.) < 1e-6:
            return "sinking"
        return "grip" if self.now > self.grips[k] - 1e-6 else None      # last: a second attempt can lift this one alone

    def touch(self, k, t, f, geom, real):
        z, gap = self.open.get(k), self.gap(k)
        new = z is None or t - z["end"] > GAP + 1e-8
        if new:
            z = self.open[k] = dict(hand=k, start=t, end=t, peak_N=0., phase=self.phase, geom=geom, fault=None,
                                    impact_mm_s=1e3 * real[0], down_mm_s=0., side_mm_s=0., open_mm=1e3 * gap)
            self.touches.append(z)
        z["end"], z["peak_N"] = t, max(z["peak_N"], f)
        z["down_mm_s"], z["side_mm_s"], z["open_mm"] = max(z["down_mm_s"], 1e3 * real[0]), max(z["side_mm_s"], 1e3 * real[1]), min(z["open_mm"], 1e3 * gap)
        if z["fault"] in (None, "grip"):
            z["fault"] = self.fault(k, t, new, real, gap) or z["fault"]
        return z

    def contact(self, t, force, geom, real, accident):
        """One tick of forbidden contacts: fingertips on the support, and whether anything else touched."""
        touches = [self.touch(k, t, f, geom[k], real[k]) for k, f in force.items()]
        if accident or touches:
            self.ticks.append((t, accident, touches))

    def accident(self):
        """Start of the first 20 ms without a break of contact that no deliberate touch explains. Asked at the end, when it is known which were."""
        n, last = 0, -1.
        for t, other, touches in self.ticks:
            n = (n if t - last < 1.5 * self.tick else 0) + 1 if other or any(z["fault"] for z in touches) else 0
            last = t
            if n * self.tick + 1e-8 >= .02:
                return round(max(0., t - .02), 4)
        return None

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

    def retreat(self):
        """Metres from where a hand let go last to where it is now, the least of the hands that should have let go last. A way down is
        not counted: the hand is then beside the article or round it, not away from it. None while one has never let go."""
        k, out = self.robot.task, []
        for tag in k.last_arm:
            if tag not in self.let_go or tag in self.closed:
                return None
            x, y, z = k.tcp["ab".index(tag)] - self.let_go[tag]
            out.append(float(np.linalg.norm([x, y, max(0., z)])))
        return min(out)

    def report(self, spans=()):
        """``spans``: (first, last) of every other forbidden contact, from score/grazes.py."""
        k, away = self.robot.task, self.retreat()
        return dict(retreat_mm=None if away is None else 1e3 * away, windows=dict(grip=k.grip, take=k.take, share=k.share, release=k.release, stop=k.stop), phases=self.phases,
                    at_release=self.at_release, drop=self.drop, **self.contacts(spans))

    def contacts(self, spans=()):
        """accident_s: first contact of the first accident of 20 ms. feel_N, tip_N: highest peak of the deliberate and of all touches."""
        peaks, felt = [z["peak_N"] for z in self.touches], [z for z in self.touches if not z["fault"]]
        kept = sorted(sorted(self.touches, key=lambda z: -z["peak_N"])[:KEPT], key=lambda z: z["start"])
        at = self.accident()
        if at is not None:
            at = began(at, [*spans, *((round(z["start"], 4), round(z["end"], 4)) for z in self.touches if z["fault"])], self.tick)
        return dict(accident_s=at, touch_count=len(peaks), tip_N=max(peaks, default=None),
                    touches=[dict(z, start=round(z["start"], 4), end=round(z["end"], 4), deliberate=not z["fault"]) for z in kept],
                    feel_N=max((z["peak_N"] for z in felt), default=None), feel_s=min((round(z["start"], 3) for z in felt), default=None))
