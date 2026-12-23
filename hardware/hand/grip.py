"""Grip bench: one hand (two for the plate) on driven slides picks an article up, carries it, shakes it and lets the
grip force fade until it slips. No arm, no planner, no room. Simulation only.

  python -m simq smoke --entry hardware.hand.grip:one --params '{"object": "spoon", "hand": "slim"}'
  python -m hardware.hand.grip jobs > jobs.jsonl            the full matrix
  python -m simq submit --batch NAME --track pkg5 --entry hardware.hand.grip:one --jobs jobs.jsonl
  python -m hardware.hand.grip table NAME                   counts and margins
  python -m hardware.hand.grip csv NAME                     one line per run, as kept in grip_runs.csv

Parameters of a job, with defaults:
  object  mug, spoon, plate (two hands on opposite rims, as the planner carries it), rim (the same plate held by one hand), cuff
          (surrogate, see below)
  hand broad   spring lock|ideal|off   mu 0.7   factor 1.0   force N per jaw, default the planner's   seeds [0, 1, 2, 3, 4]
  close   slow (mjcf.Closing) | fast (full force command from the start, 15 mm/s into the object, as the planner's program does)
  test    fade (after the carry the hand lets go slowly) | pull (after the carry a level force along the fingers' width grows by 8 N/s)
          | place (the carry backwards: down, for hang also back over the edge, open, draw back)
  idea    for rim: pinch (10 mm deep, pads flat on the sloping wall) | deep (19 mm) | fork | hang, see below
  cases   a list of such parameter sets, run one after the other
  save    folder for trace.jsonl and view.png of the first seed, for looking only

mu scales the article's friction (nominal 0.63), as condition mu70 of score/error_injection.py does; the grip force stays the one the
planner picks at nominal friction, up to what the servo can hold. mu 0.02 is the negative control: what is still carried then is held
by its shape, not by friction. factor is the cap rule of mjcf.py. Seed 0 is the nominal pose; the others move the hand by up to 2 mm
across, 5 mm along the finger width and 3 degrees and change the mass by 10 %. They are development seeds of this bench and share
nothing with any room set.

Jaw drive and toe are those of mjcf.py, the same as on the simulated robot. The motor's inertia weighs like 140 kg on each jaw: what the
article feels first is the speed, not the force command. A plate's rim stands within the 9 mm that Closing runs fast, so it is still met at
15 mm/s.

One hand on a plate rim. "fork": the plate stands 68 mm over the edge of the table, the lower finger goes under its flat base and the
upper one presses on the rim near the heel, so the weight turns the plate against two fingers 40 mm apart. Getting it over the edge is not
simulated. "hang": the hand pinches the rim, tips the plate up over its far edge and carries it hanging.

cuff is a surrogate, not cloth: two plies of six hinged plates, 80 x 126 mm, 6 mm thick together and 0.6 kg, folded at
the top, soft contact, held in the air until the fingers have closed. It checks a folded edge between the toes and
nothing else about textiles. The cuff series and the cloth solver are paused by the owner.

Gates, held for the whole carry: lifted 40 mm, slip at the grip at most 12 mm (both as robot/fingers.py), both fingers
touching for 90 % of the time, tilt in the hand at most 12 degrees (robot/home.py; not for the cuff), clear of the table. Fade and
pull are not gates: they give the grip force at which the article starts to slide and the side force that moves it 2 mm.

Simulated friction creeps: a held article drifts slowly at any grip, the cuff by about half a millimetre a second. So the fade looks at the speed.
slides_at_N is the mean normal force per finger when the article begins to run away from the hand, BEGIN faster than it crept before the
fade, if it then goes on to SLIDE; ``creep_mm_s`` is that creep. needs_N is the same force from weight and friction alone, see ``needs``. Weight that
hangs beside the fingers also twists the grip, so a run may slide earlier than that. A light article is let go rather than slides: the
jaws jump the last 0.5 N within 20 ms, when their own friction gives way, so a spoon can't be read finer than that. A plate in two hands
rests on the lower finger of each and sinks as that finger gives way, before friction is used up. Until batch pkg5-grip05 the column was "slips_below_N", a drift of 0.3 mm. It was wrong for the cuff and the spoon.
"""
import argparse
from dataclasses import replace
import json
from math import acos, atan2, cos, degrees, pi, sin
import sys
import time

import mujoco as mj
import numpy as np

from robot import home_layout as layout, home_room, series
from robot.ledger import digest
from robot.machine import DESIGNS, Build, vec

from . import mjcf, params as P

TABLE, REACH, DT, TICK = .4, .155, .00025, .005
IDEAS = dict(pinch=-.019, deep=-.010, fork=None, hang=-.010)       # of the rim, with the height of the hand's centre along the wall
OBJECTS = ("mug", "spoon", "plate", "rim", "cuff")
PRESS = .0015               # a sprung toe is pushed this far into a flat top before it closes on a spoon
PULL = 8.                   # N/s
SLIDE, BEGIN, LOOK = 5., 1., 2      # mm/s above the creep that count as sliding, mm/s at which it begins, and ticks over which speed is taken
PLY, CUFF = .0015, dict(width=.080, rows=6, row=.021, mass=.6)
TOES = ("strip", "nose")


def cuff(mu):
    """Folded strip hanging from a bar. Each ply is a chain of plates with weak hinges."""
    w, n, row, mass = .5 * CUFF["width"], CUFF["rows"], CUFF["row"], CUFF["mass"] / (2 * CUFF["rows"] + 1)
    law = f'priority="1" friction="{mu} .003 .0001" condim="4" solref=".012 1" rgba=".75 .3 .35 1"'
    out = (f'<body name="article" pos="0 0 {TABLE + .30}"><freejoint name="object"/>'
           f'<geom name="fold" type="capsule" fromto="{-w} 0 0 {w} 0 0" size="{PLY}" mass="{mass}" {law}/>')
    for side in (1, -1):
        for k in range(n):
            out += (f'<body name="ply{side}{k}" pos="0 {side * PLY if not k else 0} {-row if k else 0}">'
                    f'<joint name="bend{side}{k}" type="hinge" axis="1 0 0" stiffness=".004" damping=".0008"/>'
                    f'<geom name="cloth{side}{k}" type="box" pos="0 0 {-.5 * row}" size="{w} {PLY} {.48 * row}" mass="{mass}" {law}/>')
        out += "</body>" * n
    return out + "</body>"


def grasps(d):
    """[(tag, TCP pose, width, force)] as the Fable planner grips the article in the nominal pose."""
    from fable import skills, skills_bimanual as two
    from fable.kin import hand_axes
    at = np.array([0., 0., TABLE])
    if d["item"] == "mug":
        g = skills.round_grasps(d, at, [0.])[0]
        return [("a", g.tcp, g.width, skills.squeeze(d, g.force))]
    if d["item"] == "spoon":
        g = skills.spoon_grasps(d, at)[0]
        return [("a", g.tcp, g.width, g.force)]
    if d["item"] == "cuff":
        return [("a", np.array([0., 0., TABLE + .30 + .007, 0., pi / 2., 0.]), 4 * PLY, 15.)]
    r, h = .5 * d["dims"][0], d["dims"][2]
    if d.get("idea") == "fork":                             # level, closing up and down, the rim 2 mm in front of the frame side of the heel
        return [("a", np.array([0., r + .128 - REACH, TABLE + .5 * h, -.5 * pi, 0., .5 * pi]), h, mjcf.FORCE)]
    sigma = IDEAS[d.get("idea", "pinch")]                   # rim pinch of skills_bimanual, pads along the sloping wall
    tilt = min(atan2(r * .16, h - .004), .775)
    inner = r - .008
    inset = .5 * (inner - np.sqrt(inner**2 - .032**2)) + .0025
    out = []
    for tag, az in (("a", .5 * pi), ("b", -.5 * pi))[:1 if d["hands"] == 1 else 2]:
        point = [(r - .004) * cos(az), (r - .004) * sin(az), h]
        hold = two.wall_holds("down", point, az, tilt, 0., sigma, 0., inset, .008)[0]
        # One hand alone has to hold the moment of the plate as well: give it all the force there is.
        out.append((tag, np.r_[hold.rel[:3] + at, hold.rel[3:]], hold.width, 10. if d["hands"] == 2 else mjcf.FORCE))
    assert all(hand_axes(g[1])[2, 0] < 0. for g in out)
    return out


def ramp(t, a, b):
    u = np.clip((t - a) / (b - a), 0., 1.)
    return u**3 * (10. + u * (6. * u - 15.))


def roll(d, angle):
    """(turn matrix, shift) of a plate tipped by ``angle`` over its far edge: first over the foot, then over the rim."""
    r, h = .5 * d["dims"][0], d["dims"][2]
    foot, first = np.array([0., -.84 * r, TABLE]), atan2(h, .16 * r)
    turn = lambda a: np.array([[1., 0., 0.], [0., cos(a), -sin(a)], [0., sin(a), cos(a)]])
    a = min(angle, first)
    R, x = turn(a), foot - turn(a) @ foot
    if angle > first:
        edge = R @ np.array([0., -r, TABLE + h]) + x
        S = turn(angle - first)
        R, x = S @ R, S @ x + edge - S @ edge
    return R, x + [0., 0., .002 * min(1., angle / .2)]


class Bench:
    def __init__(self, p, seed):
        self.item = p["object"]
        p = self.p = dict(USUAL, **p)
        rng = np.random.default_rng([seed, 512])
        jolt = rng.uniform(-1., 1., 4) * (seed > 0)
        kind = "plate" if self.item in ("plate", "rim") else self.item
        d = dict(layout.nominal("spoon" if kind == "cuff" else kind), item=kind, x=0., y=0., z=TABLE, drive=0., yaw=0.)
        d["hands"], d["idea"] = 2 if self.item == "plate" else 1, p["idea"]
        self.d, self.idea = d, p["idea"] if self.item == "rim" else "pinch"
        self.grips = [(t, pose, w, min(p.get("force") or f, mjcf.PEAK if p.get("force") else mjcf.FORCE)) for t, pose, w, f in grasps(d)]
        d["mu"] = mu = .63 * p["mu"]
        d["dims"] = [*d["dims"][:3], d["dims"][3] * (1. + .1 * jolt[3])]
        b = Build(DESIGNS["outboard155"], DT)
        b.flags = '<flag multiccd="enable"/>'
        article = cuff(mu) if kind == "cuff" else home_room.article(d)
        b.jaw_series = series.Spec(**dict(mjcf.DRIVE, force=mjcf.PEAK))
        edge = .5 * d["dims"][0] - .068 if self.idea == "fork" else .25
        b.bodies.append(f'<geom name="surface" type="box" pos="0 {edge - .25} {TABLE - .02}" size=".25 .25 .02" priority="2" friction=".36 .003 .0001"/>')
        b.bodies.append(article)
        if kind == "cuff":
            b.equalities.append('<weld name="hang" body1="article" solref=".01 1"/>')
        self.start, self.gaps = {}, {}
        for tag, pose, width, _ in self.grips:
            pose = np.array(pose)
            R = self.axes(pose)
            pose[:3] += R[:, 1] * .002 * jolt[0] + R[:, 2] * .005 * jolt[1] + [0., 0., .0004 * abs(jolt[1])]
            pose[3] += .052 * jolt[2]
            R = self.axes(pose)
            if self.item == "spoon" and p["spring"] != "off":
                pose[2] -= PRESS + .0004
            quat = np.zeros(4)
            mj.mju_mat2Quat(quat, R.ravel())
            self.start[tag] = pose[:3] - REACH * R[:, 0], R
            self.gaps[tag] = min(.104, width + .026)
            mjcf.bench(b, tag, p["hand"], self.start[tag][0] - .07 * R[:, 0], quat, self.gaps[tag], p["spring"])
        names = [g.split('"')[0] for g in article.split('<geom ')[1:] for g in [g.split('name="')[1]]]
        b.pairs += mjcf.pairs([t + s + n for t in self.start for s in "lr" for n in TOES], names, mu, p["factor"], ".012 1" if kind == "cuff" else ".005 1")
        self.xml = b.xml()
        self.m = m = mj.MjModel.from_xml_string(self.xml)
        self.v = v = mj.MjData(m)
        for name, q in b.start.items():
            v.joint(name).qpos[0] = q
        mj.mj_forward(m, v)
        self.jaws = {t: series.Reading(b, v, t, {}) for t in self.start}
        self.lock = mjcf.Lock(m)
        self.obj = m.body("article").id
        self.pads = {m.geom(t + s + n).id: (t + s, n) for t in self.start for s in "lr" for n in ("pad", *TOES)}
        self.article = {i for i in range(m.ngeom) if m.body_rootid[m.geom_bodyid[i]] == self.obj}
        self.table = m.geom("surface").id
        self.wrist = {t: m.body(t + "wrist").id for t in self.start}
        self.give = {t + s: m.joint(t + s + "give").id for t in self.start for s in "lr"} if p["spring"] != "off" else {}
        self.events, self.force = {}, {}

    @staticmethod
    def axes(pose):
        from fable.kin import hand_axes
        return hand_axes(pose)

    def plan(self):
        """Times of the program, s."""
        fast = self.p["close"] == "fast"
        close, lift = 1.05, 3.65
        self.closing = {} if fast else {t: mjcf.Closing() for t in self.gaps}
        up = 3. if self.idea == "hang" else 0.
        self.t = dict(down=(.1, .9), close=close, tip=(lift, lift + up), lift=(lift + up, lift + up + .9), y=(lift + up + 1.7, lift + up + 2.7),
                      x=(lift + up + 2.7, lift + up + 3.7), fade=(lift + up + 4.1, lift + up + 9.1))
        if self.p["test"] == "place":
            a = self.t["fade"][0]
            self.t.update(back=(a, a + .9), untip=(a + .9, a + .9 + up), open=a + 1.1 + up, out=(a + 2.1 + up, a + 2.7 + up))
            return a + 3.2 + up
        return self.t["fade"][1]

    def drive(self, t):
        v, T = self.v, self.t
        place = self.p["test"] == "place"
        rise = .06 * (ramp(t, *T["lift"]) - (ramp(t, *T["back"]) if place else 0.))
        tipped = 0. if self.idea != "hang" else ramp(t, *T["tip"]) - (ramp(t, *T["untip"]) if place else 0.)
        near = ramp(t, *T["down"]) - (ramp(t, *T["out"]) if place else 0.)
        shake = [.006 * sin(5. * pi * (t - T[k][0])) * (T[k][0] <= t < T[k][1]) for k in "xy"]
        S, x = roll(self.d, .5 * pi * tipped) if tipped > 0. else (np.eye(3), np.zeros(3))
        for tag, _, width, force in self.grips:
            at, R = self.start[tag]
            step = .07 * R[:, 0] * near + S @ at + x - at + [shake[0], shake[1], rise]
            for a, value in zip("xyz", step):
                v.actuator(tag + a).ctrl[0] = value
            v.actuator(tag + "turn").ctrl[0] = R[0, 2] * atan2(S[2, 1], S[1, 1])
            u = -force
            if t < T["close"]:
                u = 0.
            elif self.closing:
                gap = np.rint(2e4 * (v.joint(tag + "l").qpos[0] + v.joint(tag + "r").qpos[0])) * .5 * 5e-5
                u = -self.closing[tag](gap, force)
            if t >= T["fade"][0] and self.p["test"] == "fade":      # a drive without friction, or the grip would stay and then let go at once
                u = -force * max(0., 1. - (t - T["fade"][0]) / 4.)
                series.EFFICIENCY, self.jaws[tag].plant = 1., replace(self.jaws[tag].plant, friction=0.)
            if place and t >= T["open"]:
                u = force
            v.actuator(tag + "l").ctrl[0] = v.actuator(tag + "r").ctrl[0] = u if t < T["fade"][0] or v.joint(tag + "l").qpos[0] < .5 * self.gaps[tag] else 0.
        if t >= T["fade"][0] and self.p["test"] == "pull":
            v.xfrc_applied[self.obj, :3] = PULL * (t - T["fade"][0]) * self.side()

    def side(self):
        """Level direction along the fingers' width, across the closing direction."""
        d = np.cross(self.start["a"][1][:, 1], [0., 0., 1.])
        return d / np.linalg.norm(d) if np.linalg.norm(d) > .1 else self.start["a"][1][:, 2]

    def look(self):
        """Normal force and contact centre per finger, table contact of article and toes."""
        m, v, f = self.m, self.v, np.zeros(6)
        load = {k: 0. for k in sorted({n for n, _ in self.pads.values()})}
        toe, centre, table, touch = dict(load), {t: np.zeros(4) for t in self.start}, 0., 0.
        for i in range(v.ncon):
            a, b = v.contact.geom[i]
            for g, h in ((a, b), (b, a)):
                if g in self.pads and (h in self.article or h == self.table):
                    mj.mj_contactForce(m, v, i, f)
                    finger, part = self.pads[g]
                    if h == self.table:
                        touch += f[0]
                        continue
                    load[finger] += f[0]
                    toe[finger] += f[0] * (part != "pad")
                    centre[finger[0]] += np.r_[v.contact.pos[i], 1.] * max(f[0], 1e-9)
                elif g == self.table and h in self.article:
                    mj.mj_contactForce(m, v, i, f)
                    table += f[0]
        return load, toe, centre, table, touch

    def squeeze(self):
        """{finger: normal force of the article on it now, N}, only fingers that touch it"""
        load, f = {}, np.zeros(6)
        for i, (a, b) in enumerate(self.v.contact.geom.tolist()):
            finger = self.pads.get(a) if b in self.article else self.pads.get(b) if a in self.article else None
            if finger:
                mj.mj_contactForce(self.m, self.v, i, f)
                load[finger[0]] = load.get(finger[0], 0.) + f[0]
        return load

    def inside(self, tag, point):
        return self.v.xmat[self.wrist[tag]].reshape(3, 3).T @ (point - self.v.xpos[self.wrist[tag]])

    def held(self, tag):
        p, _ = self.mark[tag]
        return self.inside(tag, self.v.xpos[self.obj] + self.v.xmat[self.obj].reshape(3, 3) @ p)

    @staticmethod
    def speed(drift, k=None):
        """mm/s over the LOOK ticks before tick k."""
        k = len(drift) - 1 if k is None else k
        return (drift[k][0] - drift[k - LOOK][0]) / (LOOK * TICK)

    def began(self, drift, creep):
        """Mean force per finger when the article stopped creeping and began to slide."""
        k = len(drift) - 1
        while k > LOOK and self.speed(drift, k) > creep + BEGIN:
            k -= 1
        return drift[k][1]

    def needs(self):
        """Mean normal force per finger that weight and friction ask for, N. The fingers stand at an angle to the vertical: ``steep`` is the share of a
        normal force that lifts, ``flat`` that of friction. One hand must hold the sideways push of its lower finger with the other one. Two
        hands on opposite sides push against each other, and the lower finger of each can carry alone."""
        mu, hands = self.d["mu"], len(self.wrist)
        weight = 9.81 * self.m.body_subtreemass[self.obj] / hands
        steep = float(np.mean([abs(self.v.xmat[w].reshape(3, 3)[2, 1]) for w in self.wrist.values()]))
        flat = np.sqrt(max(0., 1. - steep**2))
        return float(weight * (max(flat / mu, steep) if hands == 1 else 1. / (steep + mu * flat)) / 2.)

    def flag(self, t, name, bad):
        if bad and name not in self.events:
            self.events[name] = round(t, 3)

    def run(self, trace=None):
        with mjcf.losses():
            return self._run(trace)

    def _run(self, trace):
        m, v, end = self.m, self.v, self.plan()
        T, n = self.t, round(TICK / DT)
        out = dict(slip_mm=0., tilt_deg=0., lift_mm=1e4, peak_close_N=0., peak_carry_N=0., touch_N=0., contact=0., give_mm=0., reach_mm=None,
                   hit_mm_s=None, grip_N=None, motor_Nm=0., slides_at_N=None, needs_N=None, creep_mm_s=None, pull_N=None, rest_mm=None, rest_deg=None, set_N=0.)
        carried = seen = 0
        self.mark = up = fade0 = None
        drift = []                                              # (slip, mean force per finger) of every tick from .4 s before the fade
        tags = list(self.jaws)
        slides = [[m.joint(t + s).dofadr[0] for s in "lr"] for t in tags]
        for k in range(round(end / TICK)):
            t = k * TICK
            self.drive(t)
            part = "peak_close_N" if self.mark is None else "peak_carry_N"
            for j in range(n):
                for x in self.jaws.values():
                    x.before()
                was = -.5 * v.qvel[slides].sum(1)
                mj.mj_step(m, v)
                for x in self.jaws.values():
                    x.sample(t + j * DT, DT)
                if T["close"] <= t < T["fade"][0]:          # every step of .25 ms: a blow is over within a tick
                    now = self.squeeze()
                    if now:
                        out[part] = max(out[part], *now.values())
                        if out["hit_mm_s"] is None and max(now.values()) > 0.:
                            out["hit_mm_s"] = 1e3 * max(float(was[tags.index(f[0])]) for f in now)
            if not np.isfinite(v.qpos).all() or v.time < t:
                self.flag(t, "solver", True)
                return out
            load, toe, centre, table, touch = self.look()
            self.lock(m, v)
            for j in self.give.values():
                out["give_mm"] = max(out["give_mm"], -1e3 * float(v.qpos[m.jnt_qposadr[j]]))
            out["touch_N"] = max(out["touch_N"], touch)
            R = v.xmat[self.obj].reshape(3, 3)
            tag = next(iter(self.start))
            H = v.xmat[self.wrist[tag]].reshape(3, 3)
            if self.mark is None and t >= min(T["lift"][0], T["tip"][0]) - TICK:
                if self.item == "cuff":
                    v.eq_active[m.equality("hang").id] = 0
                if min(load.values()) <= 0.:
                    self.flag(t, "grip", True)
                    return out
                self.mark, up, z0 = {}, H.T @ R[:, 2], v.xpos[self.obj][2]
                for tag, c in centre.items():
                    point = c[:3] / c[3]
                    self.mark[tag] = R.T @ (point - v.xpos[self.obj]), self.inside(tag, point)
                out["reach_mm"] = round(1e3 * float(np.mean([h[0] for _, h in self.mark.values()])), 1)
            if self.mark:
                slip = max(np.linalg.norm(self.held(tag) - h) for tag, (_, h) in self.mark.items()) * 1e3
                if t >= T["fade"][0] - .4:
                    drift.append((slip, sum(load.values()) / len(load)))
                if t < T["fade"][0]:
                    out["slip_mm"] = max(out["slip_mm"], slip)
                    out["tilt_deg"] = max(out["tilt_deg"], degrees(acos(np.clip((H.T @ R[:, 2]) @ up, -1., 1.))))
                    out["motor_Nm"] = max(out["motor_Nm"], *(abs(float(x.act.force[0])) for x in self.jaws.values()))
                    if t >= T["lift"][1]:
                        seen += 1
                        carried += min(load.values()) > .05
                        out["lift_mm"] = min(out["lift_mm"], 1e3 * (v.xpos[self.obj][2] - z0))
                        self.flag(t, "table", table > 0.)
                    self.flag(t, "slip", slip > 12.)
                    self.flag(t, "tilt", self.item != "cuff" and out["tilt_deg"] > 12.)
                else:
                    if fade0 is None:
                        fade0, out["grip_N"] = slip, min(load.values())
                        out["creep_mm_s"] = creep = (drift[-1][0] - drift[0][0]) / (TICK * (len(drift) - 1))
                        out["needs_N"] = self.needs()
                    if self.p["test"] == "place":
                        out["set_N"] = max(out["set_N"], table)
                    elif self.p["test"] == "pull":
                        if out["pull_N"] is None and slip > fade0 + 2.:
                            out["pull_N"] = PULL * (t - T["fade"][0])
                    elif not self.events and self.speed(drift) > creep + SLIDE:      # what has fallen already can't tell
                        out["slides_at_N"] = self.began(drift, creep)
                if out["slides_at_N"] is not None or out["pull_N"] is not None:
                    break
            if trace is not None and k % 10 == 0:
                trace.append(dict(t=round(t, 3), grip={f: round(x, 2) for f, x in load.items()}, toe={f: round(x, 2) for f, x in toe.items()},
                                  table=round(table, 2), touch=round(touch, 2), article=(1e3 * v.xpos[self.obj]).round(1).tolist(),
                                  jaw=[round(1e3 * float(v.joint(f).qpos[0]), 2) for f in load], qpos=v.qpos.tolist(),
                                  give=[round(1e3 * float(v.qpos[m.jnt_qposadr[j]]), 2) for j in self.give.values()]))
        if self.p["test"] == "place":
            out["rest_mm"], out["rest_deg"] = 1e3 * float(v.xpos[self.obj][2] - TABLE), degrees(acos(np.clip(R[2, 2], -1., 1.)))
            self.flag(end, "place", abs(out["rest_mm"]) > 3. or out["rest_deg"] > 3. or max(load.values()) > 0. or table <= 0.)
        out["contact"] = carried / max(seen, 1)
        self.flag(T["fade"][0], "lift", out["lift_mm"] < 40.)
        self.flag(T["fade"][0], "contact", out["contact"] < .9)
        return out


def save(folder, bench, trace):
    """Six moments of the run from two sides, and the trace."""
    from pathlib import Path

    from matplotlib import image
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "trace.jsonl").write_text("".join(json.dumps(r) + "\n" for r in trace))
    m, v, T = bench.m, mj.MjData(bench.m), bench.t
    m.vis.global_.offwidth, m.vis.global_.offheight = 640, 480
    camera, rows = mj.MjvCamera(), []
    renderer = mj.Renderer(m, 480, 640)
    for az, el in ((35., -20.), (0., -5.)):
        row = []
        for t in (0., T["close"], T["lift"][0], T["lift"][1], T["fade"][0], T["fade"][1]):
            v.qpos[:] = min(trace, key=lambda r: abs(r["t"] - t))["qpos"]
            mj.mj_forward(m, v)
            camera.azimuth, camera.elevation, camera.distance, camera.lookat[:] = az, el, .6, v.xpos[bench.obj] + [0., 0., .04]
            renderer.update_scene(v, camera)
            row.append(renderer.render()[::2, ::2].copy())
        rows.append(np.concatenate(row, 1))
    renderer.close()
    image.imsave(folder / "view.png", np.concatenate(rows))


def run(p, seed, trace=None):
    start = time.perf_counter()
    bench = Bench(p, seed)
    built = time.perf_counter() - start
    out = bench.run(trace)
    held = not bench.events
    out.update(force_N=bench.grips[0][3], params_sha256=P.sha(), seed=seed)
    cause = "none" if held else "simulation" if "solver" in bench.events else "gripping" if "grip" in bench.events else "carrying"
    record = dict(
        format="run/1", source="sim", controller="grip-bench", body="bench", hand=p["hand"], stepper="python",
        options={k: p[k] for k in ("spring", "factor", "close", "test", "idea")} | dict(force_N=bench.grips[0][3]),
        request=dict(set="hand-grip", index=seed, task="hold-" + p["object"], cell="bench", familiar=True),
        condition=dict(name="base" if p["mu"] == 1. else f"mu{100 * p['mu']:.0f}", pos_mm=0., low_mm=0., zero_mrad=0., play_mrad=0., mu_scale=p["mu"]),
        executed=True, delivered_with_touch=held, delivered=held, strict=held, cause=cause, refusal=None, events=list(bench.events), event_s=bench.events,
        metrics={k: round(float(x), 4) if isinstance(x, (float, np.floating)) else x for k, x in out.items()},
        hashes=dict(assets=digest(bench.xml.encode())), plan_s=round(built, 3), sim_s=round(time.perf_counter() - start - built, 3),
        duration_s=round(float(bench.v.time), 3))
    from rig import record as fmt
    return fmt.check(fmt.clean(record)), bench


USUAL = dict(hand="broad", spring="lock", mu=.7, factor=1., seeds=[0, 1, 2, 3, 4], close="slow", test="fade", idea="pinch")


def one(p):
    if "cases" in p:
        return dict(runs=[r for c in p["cases"] for r in one(c)["runs"]])
    p = dict(USUAL, **p)
    if p["object"] not in OBJECTS or p["hand"] not in P.HANDS or p["spring"] not in mjcf.SPRINGS or p["idea"] not in IDEAS or (
            p["close"] not in ("slow", "fast") or p["test"] not in ("fade", "pull", "place")):
        raise ValueError(f"Unknown setting in {p}")
    if p.get("save"):
        trace = []
        record, bench = run(p, p["seeds"][0], trace)
        save(p["save"], bench, trace)
        return dict(runs=[record])
    return dict(runs=[run(p, s)[0] for s in p["seeds"]])


def jobs():
    """24 jobs. The matrix of the first round again, 40 cases of 5 seeds, in ten jobs; both ways to close on spoon and plate with the full steady force; the side pull
    with ordinary and with hardly any friction; and three more ideas for one hand on the plate. Every object is also tried with hardly any friction (0.02)."""
    for item in OBJECTS:
        for hand in P.HANDS:
            more = [] if item in ("mug", "spoon", "plate") else [dict(object=item, hand=hand, mu=.02)]       # those three have it with the side pull
            yield dict(cases=[dict(object=item, hand=hand, spring=s, mu=mu) for s, mu in (("lock", .7), ("ideal", .7), ("off", .7), ("lock", 1.))] + more)
    for hand in P.HANDS:
        yield dict(cases=[dict(object=item, hand=hand, close=c, force=round(mjcf.FORCE, 1)) for item in ("spoon", "plate") for c in ("slow", "fast")])
        for item in OBJECTS[:3]:
            yield dict(cases=[dict(object=item, hand=hand, mu=mu, test="pull") for mu in (1., .7, .35, .02)])
        for idea in ("deep", "fork", "hang"):
            yield dict(cases=[dict(object="rim", hand=hand, idea=idea, mu=mu, test=t) for mu, t in ((.7, "place"), (.7, "fade"), (.7, "pull"), (.02, "fade"))])


def groups(lines):
    """{setting: runs} of finished jobs, with the setting read from the record itself."""
    out = {}
    for line in lines:
        for r in line["record"]["runs"] if line["status"] == "done" else []:
            o = r["options"]
            key = r["request"]["task"][5:], o["idea"], r["hand"], o["spring"], r["condition"]["mu_scale"], o["close"], o["test"], round(o["force_N"], 1)
            out.setdefault(key, []).append(r)
    return out


def table(lines):
    print("object idea  hand  spring   mu close test   held  slip mm  tilt deg  hit mm/s  close N  carry N  slides at N (needs)  creep mm/s  pull N  motor Nm  events")
    for key, runs in sorted(groups(lines).items(), key=lambda r: (OBJECTS.index(r[0][0]), r[0][1:])):
        def most(k, worst=max):
            x = [r["metrics"][k] for r in runs if r["metrics"][k] is not None]
            return f"{worst(x):7.1f}" + ("" if len(x) == len(runs) else "*") if x else "      -"
        events = sorted({e for r in runs for e in r["events"]})
        print(f"{key[0]:6} {key[1]:5} {key[2]:5} {key[3]:6} {key[4]:4.2f} {key[5]:5} {key[6]:5} {sum(r['delivered'] for r in runs)}/{len(runs)}  {most('slip_mm')}  "
              f"{most('tilt_deg')}  {most('hit_mm_s')}  {most('peak_close_N')}  {most('peak_carry_N')}  {most('slides_at_N')} ({most('needs_N').strip()})  {most('creep_mm_s')}  {most('pull_N', min)}  "
              f"{most('motor_Nm')}  {' '.join(events)}")


KEEP = ("force_N", "slip_mm", "tilt_deg", "lift_mm", "hit_mm_s", "peak_close_N", "peak_carry_N", "grip_N", "slides_at_N", "needs_N", "creep_mm_s", "pull_N", "give_mm", "motor_Nm", "rest_mm", "rest_deg", "set_N")


def rows(batch):
    from simq import store
    print("batch,commit,object,idea,hand,spring,mu,close,test,seed,held,events," + ",".join(KEEP))
    for line in store.results(batch):
        for r in line["record"]["runs"]:
            o, m = r["options"], [r["metrics"][k] for k in KEEP]
            print(batch, line["commit"][:9], r["request"]["task"][5:], o["idea"], r["hand"], o["spring"], r["condition"]["mu_scale"], o["close"], o["test"],
                  r["request"]["index"], int(r["delivered"]), "+".join(r["events"]), *("" if x is None else f"{x:.4g}" for x in m), sep=",")


def main():
    ap = argparse.ArgumentParser(prog="hardware.hand.grip", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("jobs", "table", "csv"))
    ap.add_argument("batch", nargs="?")
    a = ap.parse_args()
    if a.do == "jobs":
        for p in jobs():
            print(json.dumps(p))
        return
    if a.do == "csv":
        rows(a.batch)
    elif a.batch and a.batch != "-":
        from simq import store
        table(store.results(a.batch))
    else:
        table(json.loads(x) for x in sys.stdin if x.strip())


if __name__ == "__main__":
    main()
