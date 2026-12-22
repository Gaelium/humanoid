"""Development checks of package 3 through the queue. Not the project score: that is package 2's.

    python -m simq submit --batch NAME --track pkg3 --entry control.run:one --jobs jobs.jsonl

One job plans one public G7 request once and executes it under each entry of ``runs``:
``{"task", "cell", "block", "index", "runs": [{"name", "low_mm", "options", "hand", ...}]}``.
Every run is a run/1 record. ``metrics.touch`` holds the true force of the fingertips on the supporting surface;
``metrics.delivered_touch`` is delivery when that touch is allowed up to ``TOUCH_N`` newtons.
"""
import copy
import time

import mujoco as mj
import numpy as np

import control
from control.feel import lowest
from rig import g7 as sim, play, record

TOUCH_N = 25.
END = ("place", "stable", "release", "reorient", "open", "work", "solver", "drop", "tip", "canister")
STANDARD = dict(pos_mm=0., low_mm=0., zero_mrad=0., play_mrad=0., mu_scale=1.)
NAMED = {"none": {}, "tuned": dict(pos_mm=3, low_mm=2, zero_mrad=2, mu_scale=.85),
         "mid": dict(pos_mm=5, low_mm=3, zero_mrad=5, play_mrad=15, mu_scale=.7),
         "firstbuild": dict(pos_mm=10, low_mm=6, zero_mrad=5, play_mrad=15, mu_scale=.7)}


class Touch:
    """Scorer's side: force of the fingertips on the support, and every other forbidden contact."""

    def __init__(self):
        self.peak = self.ms = 0.
        self.tips = None
        self.run = 0.
        self.other = None
        self.clear = {}

    def __call__(self, robot, t, phase, closed, pairs):
        m, v, task = robot.m, robot.v, robot.task
        if self.tips is None:
            self.tips = {m.geom(a + k + "pad").id for a in "ab" for k in "lr"}
            self.wrench = np.zeros(6)
        force, bad = 0., None
        for j, (a, g) in enumerate(pairs):          # a is a robot geom when either is
            if a not in robot.mon.robot or (a in robot.mon.ground and g == robot.mon.floor) or (a, g) in task.allowed:
                continue
            if a in self.tips and g in task.support:
                mj.mj_contactForce(m, v, j, self.wrench)
                force += self.wrench[0]
            else:
                bad = m.geom(a).name, m.geom(g).name if g >= 0 else "fabric"
        if closed and not self.clear:               # true height of the tips over the support as the jaws close
            for n, k in enumerate("ab"):
                if k in closed:
                    site = v.site(k + "tcp")
                    self.clear[k] = round(1e3 * (site.xpos[2] - task.d["z"]
                                              - lowest(site.xmat.reshape(3, 3), opening(robot, n))), 2)
        self.peak = max(self.peak, force)
        self.ms += 5. * (force > 0.)
        self.run = self.run + 5. if bad else 0.
        if self.run >= 20. and self.other is None:
            self.other = [*bad, round(t, 3), phase]

    def report(self):
        return dict(peak_N=round(self.peak, 2), ms=self.ms, tip_mm=self.clear, other_collision=self.other)


def opening(robot, n):
    return float(robot.v.qpos[robot.servo.gap_q[2 * n:2 * n + 2]].sum())


def request(p):
    from fable import g7
    case, = [r for r in g7.requests([p["task"]], [p["cell"]]) if (r["block"], r["index"]) == (p["block"], p["index"])]
    return case


def plan(case, **extra):
    from fable import g7
    from robot import home_domain as domain
    room = domain.conditions(dict(case, mode="M"))
    skill = g7.skill_for(dict(case, mode="M", **extra), room, {})
    return skill.plan(), skill


def execute(case, prog, name="none", options=None, hand=None, sensors=None, lens=None, clear=None, seed=0, stream=None,
            **error):
    """One run of a planned program. ``error`` holds fields of STANDARD and wins over the named condition."""
    from score import error_injection as inj
    options = options or {}
    e = dict(STANDARD, **{**NAMED.get(name, {}), **error})
    prog = copy.deepcopy(prog)
    prog.c = dict(prog.c, mode="A", **({"variant": hand} if hand else {}))
    world, _ = inj.world_of(prog.c["room"], dict(pos=e["pos_mm"], sag=e["low_mm"], mu=e["mu_scale"]), case["seed"])
    zero = np.random.default_rng([case["seed"], 4242]).uniform(-1., 1., 12) * e["zero_mrad"] * 1e-3
    touch = Touch()
    t = time.perf_counter()
    robot = control.robot(prog, options, world=world, zero=zero, play=e["play_mrad"] * 1e-3 or None, seed=seed,
                          lens=lens, observers=(touch,), **({"sensors": sim.Sensors(**sensors)} if sensors else {}),
                          **({"clear": clear[1], "hand": hand} if clear else {}))
    ctl = control.make(prog, robot.spec, robot.kin, **options, **({"clear": clear[0]} if clear else {}))
    options = dict(options, clear=True) if clear else options
    play.run(robot, ctl, stream)
    row = robot.score()
    m, events = row["metrics"], list(row["events"])
    felt = touch.report()
    ends = [x for x in events if x in END]
    delivered = not ends and "collision" not in events
    keep = ("end_mm heading_deg tilt_deg drift_mm carry_fraction acquired_ms prior_mm rise_mm interference attempts "
            "extra_s final_sha256 canister").split()
    metrics = {k: m[k] for k in keep if k in m}
    metrics.update(touch=felt, controller=getattr(ctl, "log", {}),
                   delivered_touch=not ends and felt["other_collision"] is None and felt["peak_N"] <= TOUCH_N)
    cause = "none" if delivered else "gripping" if {"acquire", "pair", "lift"} & set(events) else \
        "reaching" if "collision" in events else "releasing"
    return record.check(record.clean(dict(
        format=record.RUN, source="sim",
        request=dict(set="g7-canister" if clear else "g7-public", index=case["index"], block=case["block"],
                     seed=case["seed"], task=case["task"], cell=case["cell"], familiar=case["cell"] in ("same", "item")),
        controller="known", options=options, body="outboard155", hand=hand or "broad", stepper=robot.stepper.name,
        condition=dict(name=name, **e), executed=True, delivered=delivered, strict=not events and delivered,
        cause=cause, refusal=None, events=events, event_s=row["event_s"], metrics=metrics,
        hashes=dict(assets=row.get("assets_sha256"), final=m.get("final_sha256")), plan_s=0.,
        sim_s=time.perf_counter() - t, duration_s=robot.i * robot.dt)))


def one(p):
    case = request(p)
    t = time.perf_counter()
    prog, skill = plan(case)
    plan_s = round(time.perf_counter() - t, 2)
    if prog is None:
        return dict(refused=True, request={k: p[k] for k in ("task", "cell", "block", "index")}, plan_s=plan_s,
                    search=record.clean(skill.summary()), runs=[])
    runs = [dict(execute(case, prog, **r), plan_s=plan_s) for r in p["runs"]]
    return dict(refused=False, notes=record.clean(prog.notes), runs=runs)
