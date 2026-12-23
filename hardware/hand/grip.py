"""Grip bench: one hand (two for the plate) on driven slides picks an article up, carries it, shakes it and lets the
grip force fade until it slips. No arm, no planner, no room. Simulation only.

  python -m simq smoke --entry hardware.hand.grip:one --params '{"object": "spoon", "hand": "slim"}'
  python -m hardware.hand.grip jobs > jobs.jsonl            the full matrix
  python -m simq submit --batch NAME --track pkg5 --entry hardware.hand.grip:one --jobs jobs.jsonl
  python -m hardware.hand.grip table NAME                   counts and margins
  python -m hardware.hand.grip csv NAME                     one line per run, as kept in grip_runs.csv

Parameters of a job, with defaults:
  object  mug, spoon, plate (two hands on opposite rims, as the planner carries it), rim (the same plate held by one
          hand at its rim, which no planner of ours does), cuff (surrogate, see below)
  hand broad   spring ideal|lock|off   mu 0.7   factor 1.0   force N per jaw, default the planner's   seeds [0, 1, 2, 3, 4]
  save    folder for trace.jsonl and view.png of seed 0, for looking only

mu scales the article's friction (nominal 0.63), as condition mu70 of score/error_injection.py does; the grip force
stays the one the planner picks at nominal friction. factor is the cap rule of mjcf.py. Seed 0 is the nominal pose;
the others move the hand by up to 2 mm across, 5 mm along the finger width and 3 degrees and change the mass by 10 %.
They are development seeds of this bench and share nothing with any room set.

spring: "ideal" is the agreed 1.4 N/mm slide. The real cartridge slides in a pocket, so a squeeze clamps it: "lock"
adds friction of params.lock_share times the measured grip force. "off" is a rigid toe. The real toe should lie
between ideal and off.

cuff is a surrogate, not cloth: two plies of six hinged plates, 80 x 126 mm, 6 mm thick together and 0.6 kg, folded at
the top, soft contact, held in the air until the fingers have closed. It checks a folded edge between the toes and
nothing else about textiles. The cuff series and the cloth solver are paused by the owner.

Gates, held for the whole carry: lifted 40 mm, slip at the grip at most 12 mm (both as robot/fingers.py), both fingers
touching for 90 % of the time, tilt at most 12 degrees (robot/home.py; not for the cuff), clear of the table. The
fade afterwards is not a gate: it gives the grip force at which the article starts to slide.
"""
import argparse
import json
from math import acos, atan2, cos, degrees, pi, sin
import sys
import time

import mujoco as mj
import numpy as np

from robot import home_layout as layout, home_room
from robot.ledger import digest
from robot.machine import DESIGNS, Build, vec

from . import mjcf, params as P

TABLE, REACH, DT, TICK = .4, .155, .00025, .005
OBJECTS = ("mug", "spoon", "plate", "rim", "cuff")
PRESS = .0015               # a sprung toe is pushed this far into a flat top before it closes on a spoon
SPEED, TOUCH = .015, .0045  # m/s per jaw, free and near contact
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
    r, h = .5 * d["dims"][0], d["dims"][2]                  # rim pinch of skills_bimanual, pads along the sloping wall
    tilt = min(atan2(r * .16, h - .004), .775)
    inner = r - .008
    inset = .5 * (inner - np.sqrt(inner**2 - .032**2)) + .0025
    out = []
    for tag, az in (("a", .5 * pi), ("b", -.5 * pi))[:1 if d["hands"] == 1 else 2]:
        point = [(r - .004) * cos(az), (r - .004) * sin(az), h]
        hold = two.wall_holds("down", point, az, tilt, 0., -.019, 0., inset, .008)[0]
        # One hand alone has to hold the moment of the plate as well: give it all the force there is.
        out.append((tag, np.r_[hold.rel[:3] + at, hold.rel[3:]], hold.width, 10. if d["hands"] == 2 else mjcf.FORCE))
    assert all(hand_axes(g[1])[2, 0] < 0. for g in out)
    return out


def ramp(t, a, b):
    u = np.clip((t - a) / (b - a), 0., 1.)
    return u**3 * (10. + u * (6. * u - 15.))


class Bench:
    def __init__(self, p, seed):
        self.p, self.item = p, p["object"]
        rng = np.random.default_rng([seed, 512])
        jolt = rng.uniform(-1., 1., 4) * (seed > 0)
        kind = "plate" if self.item in ("plate", "rim") else self.item
        d = dict(layout.nominal("spoon" if kind == "cuff" else kind), item=kind, x=0., y=0., z=TABLE, drive=0., yaw=0.)
        d["hands"] = 2 if self.item == "plate" else 1
        self.grips = [(t, pose, w, p.get("force") or f) for t, pose, w, f in grasps(d)]        # at the friction believed
        d["mu"] = mu = .63 * p["mu"]
        d["dims"] = [*d["dims"][:3], d["dims"][3] * (1. + .1 * jolt[3])]
        b = Build(DESIGNS["outboard155"], DT)
        b.flags = '<flag multiccd="enable"/>'
        article = cuff(mu) if kind == "cuff" else home_room.article(d)
        b.bodies.append(f'<geom name="surface" type="box" pos="0 0 {TABLE - .02}" size=".25 .25 .02" priority="2" friction=".36 .003 .0001"/>')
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
            xml, act, tie = mjcf.bench(tag, p["hand"], self.start[tag][0] - .07 * R[:, 0], quat, self.gaps[tag], p["spring"])
            b.bodies.append(xml)
            b.act += act
            b.equalities.append(tie)
        names = [g.split('"')[0] for g in article.split('<geom ')[1:] for g in [g.split('name="')[1]]]
        b.pairs += mjcf.pairs([t + s + n for t in self.start for s in "lr" for n in TOES], names, mu, p["factor"])
        self.xml = b.xml()
        self.m = m = mj.MjModel.from_xml_string(self.xml)
        self.v = v = mj.MjData(m)
        for tag, gap in self.gaps.items():
            for s in "lr":
                v.joint(tag + s).qpos[0] = v.actuator(tag + s).ctrl[0] = .5 * gap
        mj.mj_forward(m, v)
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
        near = {t: .5 * self.gaps[t] - .011 for t in self.gaps}
        slow = max(near[t] + .004 for t in near)            # commanded past contact, so the force limit takes over
        close = 1.05
        lift = close + .011 / SPEED + min(slow, .010) / TOUCH + .35
        self.t = dict(down=(.1, .9), close=close, lift=(lift, lift + .9), y=(lift + 1.7, lift + 2.7), x=(lift + 2.7, lift + 3.7),
                      fade=(lift + 4.1, lift + 7.1))
        return self.t["fade"][1]

    def drive(self, t):
        v, T = self.v, self.t
        rise = .06 * ramp(t, *T["lift"])
        shake = [.006 * sin(5. * pi * (t - T[k][0])) * (T[k][0] <= t < T[k][1]) for k in "xy"]
        for tag, _, width, force in self.grips:
            R = self.start[tag][1]
            step = .07 * R[:, 0] * ramp(t, *T["down"]) + [shake[0], shake[1], rise]
            for a, value in zip("xyz", step):
                v.actuator(tag + a).ctrl[0] = value
            half = .5 * self.gaps[tag]
            quick = min(.011, SPEED * max(0., t - T["close"]))
            slow = min(.010, TOUCH * max(0., t - T["close"] - .011 / SPEED))
            limit = force * (1. - .99 * np.clip((t - T["fade"][0]) / 3., 0., 1.))
            for s in "lr":
                i = v.actuator(tag + s).id
                v.ctrl[i] = half - quick - slow
                self.m.actuator_forcerange[i] = -limit, limit
        return limit / force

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

    def inside(self, tag, point):
        return self.v.xmat[self.wrist[tag]].reshape(3, 3).T @ (point - self.v.xpos[self.wrist[tag]])

    def held(self, tag):
        p, _ = self.mark[tag]
        return self.inside(tag, self.v.xpos[self.obj] + self.v.xmat[self.obj].reshape(3, 3) @ p)

    def flag(self, t, name, bad):
        if bad and name not in self.events:
            self.events[name] = round(t, 3)

    def run(self, trace=None):
        m, v, end = self.m, self.v, self.plan()
        T, n, share = self.t, round(TICK / DT), mjcf.P.lock_share()
        out = dict(slip_mm=0., tilt_deg=0., lift_mm=1e4, peak_N=0., touch_N=0., contact=0., give_mm=0., reach_mm=None)
        carried = seen = 0
        self.mark = up = fade0 = None
        out["slips_below_N"] = None
        for k in range(round(end / TICK)):
            t = k * TICK
            left = self.drive(t)
            for _ in range(n):
                mj.mj_step(m, v)
            if not np.isfinite(v.qpos).all() or v.time < t:
                self.flag(t, "solver", True)
                return out
            load, toe, centre, table, touch = self.look()
            if self.p["spring"] == "lock":
                for finger, j in self.give.items():
                    m.dof_frictionloss[m.jnt_dofadr[j]] = share * toe[finger]
            for j in self.give.values():
                out["give_mm"] = max(out["give_mm"], -1e3 * float(v.qpos[m.jnt_qposadr[j]]))
            out["peak_N"], out["touch_N"] = max(out["peak_N"], *load.values()), max(out["touch_N"], touch)
            R = v.xmat[self.obj].reshape(3, 3)
            if self.mark is None and t >= T["lift"][0] - TICK:
                if self.item == "cuff":
                    v.eq_active[m.equality("hang").id] = 0
                if min(load.values()) <= 0.:
                    self.flag(t, "grip", True)
                    return out
                self.mark, up, z0 = {}, R[:, 2].copy(), v.xpos[self.obj][2]
                for tag, c in centre.items():
                    point = c[:3] / c[3]
                    self.mark[tag] = R.T @ (point - v.xpos[self.obj]), self.inside(tag, point)
                out["reach_mm"] = round(1e3 * float(np.mean([h[0] for _, h in self.mark.values()])), 1)
            if self.mark:
                slip = max(np.linalg.norm(self.held(tag) - h) for tag, (_, h) in self.mark.items()) * 1e3
                if t < T["fade"][0]:
                    out["slip_mm"] = max(out["slip_mm"], slip)
                    out["tilt_deg"] = max(out["tilt_deg"], degrees(acos(np.clip(R[:, 2] @ up, -1., 1.))))
                    if t >= T["lift"][1]:
                        seen += 1
                        carried += min(load.values()) > .05
                        out["lift_mm"] = min(out["lift_mm"], 1e3 * (v.xpos[self.obj][2] - z0))
                        self.flag(t, "table", table > 0.)
                    self.flag(t, "slip", slip > 12.)
                    self.flag(t, "tilt", self.item != "cuff" and out["tilt_deg"] > 12.)
                else:
                    fade0 = slip if fade0 is None else fade0
                    if out["slips_below_N"] is None and slip > fade0 + 2.:
                        out["slips_below_N"] = left * self.grips[0][3]
            if trace is not None and k % 10 == 0:
                trace.append(dict(t=round(t, 3), grip={f: round(x, 2) for f, x in load.items()}, toe={f: round(x, 2) for f, x in toe.items()},
                                  table=round(table, 2), touch=round(touch, 2), article=(1e3 * v.xpos[self.obj]).round(1).tolist(),
                                  jaw=[round(1e3 * float(v.joint(f).qpos[0]), 2) for f in load], qpos=v.qpos.tolist(),
                                  give=[round(1e3 * float(v.qpos[m.jnt_qposadr[j]]), 2) for j in self.give.values()]))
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
    force, held = bench.grips[0][3], not bench.events
    slip = out["slips_below_N"]
    at = out["reach_mm"] or 176.
    out.update(force_N=force, margin=None if not slip else force / slip,
               servo_share=force * P.drive_loss(at) / P.drive_force(1.), params_sha256=P.sha(), seed=seed)
    cause = "none" if held else "simulation" if "solver" in bench.events else "gripping" if "grip" in bench.events else "carrying"
    record = dict(
        format="run/1", source="sim", controller="grip-bench", body="bench", hand=p["hand"], stepper="python",
        options=dict(spring=p["spring"], factor=p["factor"], force_N=force),
        request=dict(set="hand-grip", index=seed, task="hold-" + p["object"], cell="bench", familiar=True),
        condition=dict(name="base" if p["mu"] == 1. else f"mu{100 * p['mu']:.0f}", pos_mm=0., low_mm=0., zero_mrad=0., play_mrad=0., mu_scale=p["mu"]),
        executed=True, delivered=held, strict=held, cause=cause, refusal=None, events=list(bench.events), event_s=bench.events,
        metrics={k: round(float(x), 4) if isinstance(x, (float, np.floating)) else x for k, x in out.items()},
        hashes=dict(assets=digest(bench.xml.encode())), plan_s=round(built, 3), sim_s=round(time.perf_counter() - start - built, 3),
        duration_s=round(float(bench.v.time), 3))
    from rig import record as fmt
    return fmt.check(fmt.clean(record)), bench


def one(p):
    p = dict(dict(hand="broad", spring="ideal", mu=.7, factor=1., seeds=[0, 1, 2, 3, 4]), **p)
    if p["object"] not in OBJECTS or p["hand"] not in P.HANDS or p["spring"] not in mjcf.SPRINGS:
        raise ValueError(f"Unknown object, hand or spring in {p}")
    if p.get("save"):
        trace = []
        record, bench = run(p, p["seeds"][0], trace)
        save(p["save"], bench, trace)
        return dict(runs=[record])
    return dict(runs=[run(p, s)[0] for s in p["seeds"]])


def jobs():
    """5 objects x 2 hands x 3 springs at 0.7 friction, and the ideal spring at nominal friction: 40 jobs, 200 runs."""
    for item in OBJECTS:
        for hand in P.HANDS:
            for spring, mu in (("ideal", .7), ("lock", .7), ("off", .7), ("ideal", 1.)):
                yield dict(object=item, hand=hand, spring=spring, mu=mu)


def table(lines):
    rows = {}
    for line in lines:
        p = line["params"]
        key = p["object"], p["hand"], p["spring"], p["mu"], p.get("factor", 1.), p.get("force")
        rows[key] = line["record"]["runs"] if line["status"] == "done" else []
    print("object hand  spring mu   held   slip mm  tilt deg  force N  slides below N  servo share  peak N  events")
    for key, runs in sorted(rows.items(), key=lambda r: (OBJECTS.index(r[0][0]), r[0][1:4])):
        if not runs:
            print(*key[:4], "no record")
            continue
        most = lambda k: max(r["metrics"][k] for r in runs)
        below = [r["metrics"]["slips_below_N"] for r in runs]         # says nothing once the article was dropped
        below = f"{max(below):13.1f}" if all(below) and all(r["delivered"] for r in runs) else f"{'-':>13}"
        events = sorted({e for r in runs for e in r["events"]})
        print(f"{key[0]:6} {key[1]:5} {key[2]:6} {key[3]:.1f}  {sum(r['delivered'] for r in runs)}/{len(runs)}  {most('slip_mm'):7.2f}  "
              f"{most('tilt_deg'):7.2f}  {runs[0]['metrics']['force_N']:7.1f}  {below}  {most('servo_share'):11.2f}  "
              f"{most('peak_N'):6.1f}  {' '.join(events)}")


def rows(batch):
    from simq import store
    keep = ("force_N", "slip_mm", "tilt_deg", "lift_mm", "slips_below_N", "peak_N", "give_mm", "servo_share")
    print("batch,commit,object,hand,spring,mu,seed,held,events," + ",".join(keep))
    for line in store.results(batch):
        p = line["params"]
        for r in line["record"]["runs"]:
            m = [r["metrics"][k] for k in keep]
            print(batch, line["commit"][:9], p["object"], p["hand"], p["spring"], p["mu"], r["request"]["index"], int(r["delivered"]), "+".join(r["events"]),
                  *("" if x is None else f"{x:.4g}" for x in m), sep=",")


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
