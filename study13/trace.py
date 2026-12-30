"""One scored run with a stream of the grip of a dish beside it: which finger touches the wall where, how far each hand is beside it, and what the support does.

    python -m simq smoke --entry study13.trace:one --params '{... of score.run:one, "watch": [phases]}'

runs[n]["grip"]: rows every 10 ms of the watched phases (columns COLS), the most by phase, and of the MOST highest presses above PEAK newtons all contacts of that step. After study12/trace.py, with the same press
(score/press.py). World side: the controller gets nothing of it, and the verdicts are those of score.run.

net     the vertical force of the support on the dish beyond its weight. The press adds up normal forces as numbers, so a contact whose normal is turned round for a step counts twice (attempts.jsonl, study 12)
turned  the normal force of support contacts that point DOWN on the dish, as if the table pulled it. No real table does
off     how far a hand is beside the wall along its closing axis, at the height of its TCP, mm: more than 0 is too far out, so that the inner finger arrives first
deep    how far the tips of the open hand reach under the line of the rim along the wall, mm. 10 is planned: the fingers overlap the wall by no more
below   how far under the rim a finger touches, along the wall, mm. Under 0: on the rim or above it. None: it does not touch
"""
from contextlib import nullcontext
from unittest.mock import patch
from xml.etree import ElementTree

import mujoco as mj
import numpy as np

from robot import home_room
from score import run
from study10 import again

WATCH = "Reach", "Enter", "Grip", "Lift", "+Probe", "+feel", "+Back off"
COLS = ("t", "phase", "x", "y", "z", "tilt", "toward", "press", "net", "turned", *(f"{k}_{h}" for h in "ab" for k in ("in_N", "in_below", "out_N", "out_below", "gap", "off", "deep", "up", "cell", "tcp", "sent", "went", "asked")))
# went, asked: how far the hand is, and was sent, outwards from where it stood at the first row of "Grip", level, mm
# in_, out_: the finger inside and outside of the wall, largest normal force since the last row and place of its contact. up: what the hand lifts the dish with. toward: heading of the side that is lower
PEAK, MOST = 10., 6


class Trace:
    def __init__(self, watch):
        self.watch, self.rows, self.phases, self.most, self.peaks, self.n, self.kind, self.on = watch, [], [], {}, [], 0, None, False
        self.base = {}

    def start(self, robot):
        m, task, d = robot.m, robot.task, robot.task.d
        self.kind = np.zeros(m.ngeom, int)
        self.kind[list(robot.mon.robot)] = 2
        self.kind[list(task.object)] = 1
        self.names = [m.geom(g).name for g in range(m.ngeom)]
        self.first, self.w, self.weight = task.item.xpos.copy(), np.zeros(6), -m.opt.gravity[2] * m.body_subtreemass[task.item.id]
        a, _, h, _ = d["dims"]
        wall = m.geom("wall0").id
        q = m.geom_quat[wall]
        self.tilt = 2. * np.arctan2(q[2], q[0])
        self.rim = np.array([.5 * a - .004, h])         # of the middle of the wall: radius, height
        self.site = [m.site(k + "tcp").id for k in "ab"]
        self.clear()

    def clear(self):
        self.top, self.finger = [0., 0., 0.], np.zeros((2, 2, 2))      # press, net, turned; hand, inside or outside, force and place

    def wall(self, p):
        """(mm beside the middle of the wall, outwards; mm under the rim along the wall) of a place in the axes of the dish."""
        r, z = np.hypot(*p[:2]) - self.rim[0], p[2] - self.rim[1]
        c, s = np.cos(self.tilt), np.sin(self.tilt)
        return 1e3 * (c * r - s * z), -1e3 * (s * r + c * z)

    def look(self, robot, names=False):
        v, item, total, up, turned, lifts, held, seen = robot.v, robot.task.item, 0., 0., 0., [0., 0.], False, []
        R = item.xmat.reshape(3, 3)
        for j in range(v.ncon):
            a, b = map(int, v.contact.geom[j])
            if (self.kind[a] == 1) == (self.kind[b] == 1):
                continue
            mj.mj_contactForce(robot.m, v, j, self.w)
            f = float(self.w[0])
            if not f > 0.:
                continue
            other, sign = (a, 1.) if self.kind[b] == 1 else (b, -1.)
            frame, p = v.contact.frame[j].reshape(3, 3), R.T @ (v.contact.pos[j] - item.xpos)
            rise = sign * float(self.w[:3] @ frame[:, 2])
            if self.kind[other] == 2:
                held, name = True, self.names[other]
                i, (beside, below) = "ab".index(name[0]), self.wall(p)
                lifts[i] += rise
                if name[1:2] in "lr":
                    k = int(beside > 0.)
                    self.now[i, k] += f, f * below
            else:
                total, up = total + f, up + sign * float(frame[0, 2]) * f
                turned += f * (sign * frame[0, 2] < 0.)
            if names and f > .3:
                seen.append([self.names[other], self.names[b if other == a else a], round(f, 2), round(rise, 2), [round(1e3 * float(x), 1) for x in p], round(sign * float(frame[0, 2]), 2)])
        press = total - min(max(up, 0.), self.weight) if held else 0.
        return press, max(0., up - self.weight) if held else 0., turned if held else 0., lifts, seen

    def between(self, robot, t):
        self.now = np.zeros((2, 2, 2))
        press, net, turned, self.lifts, _ = self.look(robot)
        self.top = [max(a, b) for a, b in zip(self.top, (press, net, turned))]
        for i in (0, 1):
            for k in (0, 1):
                if self.now[i, k, 0] > self.finger[i, k, 0]:
                    self.finger[i, k] = self.now[i, k]
        most = self.most.setdefault(self.phase, [0., 0., 0., 0., 0.])       # highest press, net and turned, ms of press and of net above PEAK
        for i, x in enumerate((press, net, turned)):
            most[i] = max(most[i], round(x, 2))
        most[3], most[4] = most[3] + .25 * (press > PEAK), most[4] + .25 * (net > PEAK)
        if press > PEAK:
            if not self.peaks or t - self.peaks[-1]["t"] > .02 or press > self.peaks[-1]["press"]:
                now = dict(t=round(t, 5), phase=self.phase, press=round(press, 2), net=round(net, 2), turned=round(turned, 2), contacts=self.look(robot, True)[4])
                if self.peaks and t - self.peaks[-1]["t"] <= .02:
                    self.peaks.pop()
                self.peaks.append(now)
                if len(self.peaks) > MOST:
                    self.peaks.remove(min(self.peaks, key=lambda x: x["press"]))

    def near(self, robot):
        return self.on

    def __call__(self, robot, t, phase, closed, pairs):
        if self.kind is None:
            self.start(robot)
        self.on, self.phase = phase in self.watch, phase
        self.n += 1
        if not self.on:
            return
        self.between(robot, t)
        if self.n % 2:
            return
        if phase not in self.phases:
            self.phases.append(phase)
        x, R, v = robot.task.item.xpos, robot.task.item.xmat.reshape(3, 3), robot.v
        read, row = robot.last[4] if robot.last else (0., 0.), []
        for i, h in enumerate("ab"):
            p = v.site_xpos[self.site[i]]
            gap = 1e3 * float(robot.servo.gap()[2 * i:2 * i + 2].sum())
            goal = robot.kin[h].fk(robot.sent.q[h])[0]
            sent = goal[2]
            if phase == "Grip" and h not in self.base:
                out = R @ np.array([*(R.T @ (p - x))[:2], 0.])
                self.base[h] = p.copy(), goal.copy(), out / np.linalg.norm(out)
            p0, g0, out = self.base.get(h, (p, goal, np.zeros(3)))
            for k in (0, 1):
                f, m = self.finger[i, k]
                row += [round(float(f), 2), round(float(m / f), 1) if f else None]
            beside, below = self.wall(R.T @ (p - x))
            row += [round(float(y), 2) for y in (gap, beside, 29. + below, self.lifts[i], read[i] or 0., 1e3 * p[2], 1e3 * sent, 1e3 * (p - p0) @ out, 1e3 * (goal - g0) @ out)]
        self.rows.append([round(t, 3), self.phases.index(phase), *(round(1e3 * float(y), 2) for y in x - self.first), round(float(np.degrees(np.arccos(np.clip(R[2, 2], -1., 1.)))), 3),
                          round(float(np.degrees(np.arctan2(R[1, 2], R[0, 2]))), 0), *(round(y, 2) for y in self.top), *row])
        self.clear()


BEADS, BEAD = 48, .003       # number and radius, m


def beads(d, vessel=home_room.vessel):
    """The dish of robot/home_room.py on a ring of small balls instead of the edge of a flat cylinder. Weight, size, walls and friction are the same, and so is the height; it tips over a line 3 mm
    farther in. A ball on a flat top always has a normal that points up; the general routine for a cylinder that stands askew on a box sometimes returns one that points down."""
    parts = vessel(d)
    if d["item"] not in ("bowl", "plate"):
        return parts
    i = next(i for i, x in enumerate(parts) if x.startswith('<geom name="foot"'))
    r = float(ElementTree.fromstring(parts[i]).get("size").split()[0])
    ring = [home_room.geom(f"bead{k}", "sphere", ((r - BEAD) * np.cos(a), (r - BEAD) * np.sin(a), BEAD), [BEAD], home_room.CREAM) for k, a in enumerate(2 * np.pi * np.arange(BEADS) / BEADS)]
    return [*parts[:i], home_room.cylinder("foot", (0., 0., .004), r - .006, .004, home_room.CREAM), *ring, *parts[i + 1:]]


def one(p):
    p, traces, build = dict(p), [], run.build
    watch, short = tuple(p.pop("watch", WATCH)), p.pop("short", False)          # short: without the rows
    foot = p.pop("foot", None)                                                  # "beads": another world, never a score

    def built(prog, c, options, **kw):
        traces.append(Trace(watch))
        kw["observers"] = (*kw.get("observers", ()), traces[-1])
        with patch.object(home_room, "vessel", beads) if foot == "beads" else nullcontext():
            return build(prog, c, options, **kw)
    with patch.object(run, "build", built):
        out = again.one(p) if "draw" in p else run.one(p)                       # draw: other hidden errors, as in the second lists of round 7
    done = [x for x in traces if x.kind is not None]
    for r in out["runs"]:
        n = r["metrics"].get("order")
        if r["executed"] and n is not None and n < len(done):
            x = done[n]
            r["grip"] = dict(most=x.most, peaks=x.peaks, tilt=round(float(np.degrees(x.tilt)), 1), dims=robot_dims(x), **({} if short else dict(cols=COLS, phases=x.phases, rows=x.rows)))
    return out


def robot_dims(x):
    return dict(rim_mm=[round(1e3 * float(y), 1) for y in x.rim], weight_N=round(float(x.weight), 2))
