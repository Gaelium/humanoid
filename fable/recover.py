"""Monitored execution and autonomous recovery for planned pick-and-place programs.

``fable.execute`` plays a program open loop. This module plays the same programs on ONE
continuously stepped plant, watches signals a real machine would have, reacts, and says at
the end whether it believes the task is done.

Two sides, kept apart in the code:

* ``Plant`` is the physical side: the unchanged dynamic model (``fable.hardware.build``), the
  inherited actuator, delay, loss and quantisation models (``fable.servo``), the inherited
  ``Monitor`` and ``Task`` scorer, and the external disturbances. Its true article pose,
  contact lists, monitor events, scorer state and disturbance times stay inside it.
* ``Executor`` is the supervisor. Everything it knows comes through ``Plant.signals()``
  (encoder counts, jaw opening, wheel odometry, wrist force, all through the 20 ms feedback
  link), ``Plant.frame()`` (one depth image of the inherited synthetic camera) and its own
  commanded goals. The ``known`` input of the M and E control policies is the one declared
  exception (true room description, as in the inherited M and E modes).

Signals and what models them
    encoders      ``robot.instruments.Sensors.position`` (12 bit counts, fixed zero error)
    jaw opening   ``robot.instruments.Sensors.gap`` (0.1 mm steps)
    odometry      ``robot.instruments.Sensors.odometry`` (wheel counts, scale error)
    link          ``robot.sensor_link.Delay`` (whole 5 ms samples, 20 ms by default)
    depth         ``robot.reacquire.Camera`` = ``robot.depth.Synthetic`` rigid on the base
    wrist force   the model's ``aforce``/``bforce`` sensors, 3 axes, with the noise (0.21 N),
                  0.1 N steps, 100 Hz sampling and 0.30 low-pass of ``robot.landing``.
                  EFFORT-BASED: only the policy ``watchF`` acts on it; ``watch`` logs it.
The inherited pad contact strips are not used at all.

Detectors (thresholds in ``DEFAULTS``; false-alarm rates are measured, see the notes file)
    look/moved    article estimate at the commit look differs from the planning estimate
    look/unseen   the commit look gives no estimate
    grip/narrow   jaw opening below the expected width while closing (missed grasp)
    grip/wide     jaw opening above the expected width at the end of closing (partial grasp)
    carry/gap     jaw opening leaves the band around its value at the end of closing
    track         encoders or odometry leave the recently commanded path (obstruction)
    weigh, carry/force, bump   wrist force (effort-based, ``watchF`` only)

Reactions: stop, open, retreat along the time reverse of the motion already executed, stand
at the start pose (from which the camera saw the scene), observe, re-plan with the Fable
planner in the newly estimated room, bounded retries; otherwise DECLARE failure and stop.
An obstruction (track, bump) is answered by walking the command back to the point of the
executed path nearest to the encoders before the retreat; in the transit (before ``Enter``)
it is not tried again: the session declares ``obstructed``.

Scoring (``Plant.finish``) reports three levels, never mixed:
    strict     the inherited G9 credit rule: no ``Monitor`` event over the whole session, no
               session event (unsettled, excess, retreat, moved_during_retry, aborted_carry,
               declared failure) and every gate of the final attempt's inherited ``Task``
    delivered  every gate of the final attempt's ``Task``, earlier events ignored
    placed     end state only: within 25 mm of the goal, upright, at rest, supported, free

Simulation only. No physical result.
"""
import argparse
import contextlib
import csv
import json
import multiprocessing as mp
import os
import subprocess
import sys
import time
import traceback
from collections import Counter, deque
from math import acos, atan2, cos, degrees, hypot, pi, sin

import mujoco as mj
import numpy as np

from robot import depth, depth_pose, home_domain as domain, home_layout as layout, home_motion as motion
from robot import home_view as view, instruments
from robot.home import Task, state_hash
from robot.ledger import canonical, digest
from robot.monitor import Monitor
from robot.sensor_link import Delay
from robot.wrist_load import on_path

from . import g7, hardware, servo as joint_servo
from .compare import wilson
from .world import settings, stub_plan

ROOT = g7.ROOT
RUNS = ROOT / ".local" / "fable" / "runs"
EVIDENCE = ROOT / "fable" / "evidence"
BOOT = ("import sys, runpy; sys.path.insert(0, sys.argv.pop(1)); "
        "runpy.run_module('fable.recover', run_name='__main__', alter_sys=True)")

RATE = 200
SPAN = 140.                    # registered motion budget of one session (s); the inherited G9 used 80
LONG = depth_pose.LONG         # articles whose heading the estimator measures
G9_ONSET = dict(still=None, early=84, late=446)   # ticks, as ``robot.reacquire.ONSET``
G9_WAIT = 700
G9_ACCEL = 8.6
POLICIES = ("open", "retry", "watch", "watchF")
INPUTS = ("known", "stale", "look")
BRIEF = ("task", "camera_mount", "design", "load_audit", "dt", "variant")

# Every threshold of the supervisor. Values marked "tune" were set on the tuning seeds
# (set ``tune``, batches named in the notes) and frozen before the evaluation set ran.
DEFAULTS = dict(
    feedback_ms=20,
    # --- looks ---------------------------------------------------------------------------
    look_hold=80,          # ticks the robot stands still for one frame and its estimate (0.4 s)
    plan_hold=400,         # ticks allowed for a re-plan on the simulation clock (2.0 s)
    shift_xy=.010,         # m; commit look against the planning estimate (tune: undisturbed max 5.6 mm)
    shift_yaw=.14,         # rad; long articles only (tune)
    shift_z=.006,          # m; support height (tune)
    # --- grasp ---------------------------------------------------------------------------
    narrow_abs=.004,       # inherited rule: shortfall above max(4 mm, 7 % of the width)
    narrow_rel=.07,
    wide=.005,             # m above the expected width at the end of closing (tune: undisturbed max 0.9 mm)
    window=24,             # ticks of the final closing window (inherited 120 ms)
    # --- carry ---------------------------------------------------------------------------
    carry_gap=.0025,       # m; opening band around the value at the end of closing (tune)
    carry_ticks=4,
    # --- obstruction ---------------------------------------------------------------------
    track=.012,            # m of hand travel between encoders and the commanded path (tune: free max 4 mm)
    track_base=.015,       # m between odometry and the commanded base path (tune: free max 5 mm)
    track_ticks=6,
    track_lag=40,          # ticks of commanded history the encoders may lag behind
    # --- effort (wrist force) ------------------------------------------------------------
    weigh_min=.35,         # fraction of the category weight that must appear after the lift
    weigh_floor=.12,       # N
    keep=.45,              # fraction of the weighed load that must stay during the carry
    force_ticks=16,
    bump=8.,               # N; wrist force against its free-motion value before the grasp (tune: free max 3.6 N)
    bump_ticks=6,
    # --- reactions -----------------------------------------------------------------------
    leave=200,             # ticks of retreat from an obstruction before tracking is acted on again
    open_hold=160,         # ticks standing with the jaws reopened before backing out (0.8 s)
    stand=120,             # ticks at the start pose before the next frame (inherited 0.6 s)
    retries=2,             # grasp or carry alarms answered with a new attempt
    replans=3,             # commit looks answered with a new plan
    squeeze_gain=2.,       # jaw force multiplier after a carry alarm (capped at 22 N per jaw)
)


def unit_rows(rows):
    return g7.plain(rows)


# ============================ deployable observation helpers ==============================
def registered(camera, travel):
    """The calibrated camera moved ``travel`` metres along x (wheel odometry): estimates made
    with it are in the frame of the start pose. Calibration and odometry only."""
    eye = (camera.eye[0] + travel, camera.eye[1], camera.eye[2])
    look = (camera.look[0] + travel, camera.look[1], camera.look[2])
    return depth.Camera(eye, look, camera.width, camera.height, camera.f, camera.up)


def estimate(task, camera, image, sides=False):
    """Inherited single-frame estimator (``robot.depth_pose.estimate``), unchanged. Returns
    ``(room, report)`` or ``(None, reason)``."""
    try:
        d, report = depth_pose.estimate(task, camera, image)
    except depth_pose.Unseen as unseen:
        return None, str(unseen)
    if sides:
        from robot.side_view import include
        d = include(camera, image, d)
    return d, report


def place_of(d):
    """World position (start frame), heading and support height of the article in a room."""
    return np.array([d["x"] + d["drive"], d["y"]]), float(d["yaw"]), float(d["z"])


def shift_between(a, b):
    """Differences between two room descriptions of the same article (m, rad, m)."""
    (pa, ya, za), (pb, yb, zb) = place_of(a), place_of(b)
    dyaw = abs(atan2(sin(2. * (yb - ya)), cos(2. * (yb - ya)))) * .5
    return float(np.linalg.norm(pb - pa)), float(dyaw), float(abs(zb - za))


def moved(a, b, P):
    """Commit-look detector: does estimate ``b`` contradict the planning estimate ``a``?"""
    dxy, dyaw, dz = shift_between(a, b)
    reasons = []
    if dxy > P["shift_xy"]:
        reasons.append("xy")
    if a["item"] in LONG and dyaw > P["shift_yaw"]:
        reasons.append("yaw")
    if dz > P["shift_z"]:
        reasons.append("z")
    return reasons, dict(xy_mm=1000. * dxy, yaw_deg=degrees(dyaw), z_mm=1000. * dz)


def narrow_limit(width, P=DEFAULTS):
    """Inherited G9 rule: stop closing below the width less the larger of 4 mm and 7 %."""
    return width - max(P["narrow_abs"], P["narrow_rel"] * width)


class Track:
    """Obstruction detector on encoders and odometry.

    The measured joints are compared with every goal commanded during the last ``lag``
    ticks (command delay, feedback delay, slew limits and servo lag put the machine
    somewhere on that recent path). The error is the smallest over that history of the
    largest joint error, each joint weighted by the hand travel it causes (m)."""

    def __init__(self, P, weights):
        self.P = P
        self.w = np.tile(weights, 2)
        self.goals = deque(maxlen=P["track_lag"])
        self.bases = deque(maxlen=P["track_lag"])
        self.count = self.count_base = 0
        self.peak = self.peak_base = 0.

    def command(self, goals, base):
        self.goals.append(np.asarray(goals, dtype=float).ravel().copy())
        self.bases.append(float(base))

    def read(self, enc, odo):
        """Returns "arm", "base" or None."""
        if not self.goals:
            return None
        err = float(np.min(np.max(np.abs(np.stack(self.goals) - enc) * self.w, axis=1)))
        err_base = float(np.min(np.abs(np.asarray(self.bases) - odo)))
        self.peak, self.peak_base = max(self.peak, err), max(self.peak_base, err_base)
        self.count = self.count + 1 if err > self.P["track"] else 0
        self.count_base = self.count_base + 1 if err_base > self.P["track_base"] else 0
        if self.count >= self.P["track_ticks"]:
            return "arm"
        if self.count_base >= self.P["track_ticks"]:
            return "base"
        return None


class WristForce:
    """Wrist force channel: 100 Hz, 0.21 N noise per axis, 0.1 N steps, 0.30 low-pass (the
    constants of ``robot.landing.Landing``). Output: filtered force magnitude per arm (N)."""

    def __init__(self, seed):
        self.rng = np.random.default_rng([seed, 338])
        self.value = None
        self.tick = 0

    def read(self, raw):
        """``raw``: (2, 3) force vectors already through the delay."""
        self.tick += 1
        if self.tick % 2:
            return self.value
        obs = np.rint((np.asarray(raw) + self.rng.normal(0., .21, (2, 3))) * 10.) * .1
        self.vector = obs if self.value is None else self.vector + .30 * (obs - self.vector)
        self.value = np.linalg.norm(self.vector, axis=1)
        return self.value


# ===================================== the physical side ===================================
class Plant:
    """One continuously stepped plant with the inherited monitor and scorer.

    ``events`` are external disturbances, each a dict:
      kind "push"    accel (3,) m/s^2 applied to the article as mass x accel for ``ticks``
      kind "remove"  the article is put on the floor 3 m behind the robot
    with a trigger ``at`` (absolute tick) or ``phase`` (first tick of that phase name, in
    attempt ``attempt`` if given) plus ``delay`` ticks."""

    SETTLE = 120      # ticks after a push before the reference pose is read again (0.6 s)

    def __init__(self, c, world, events=(), feedback_ms=20):
        self.c, self.world = c, world
        self.b, self.m, self.v, xml, _ = hardware.build(dict(c, room=world), stub_plan())
        b, m, v = self.b, self.m, self.v
        self.assets = digest(xml.encode())
        if b.d.rate != RATE:
            raise ValueError("The supervisor runs on the 200 Hz servo clock")
        self.dt = b.dt
        self.count = round(1. / RATE / b.dt)
        self.servo = joint_servo.loop(b, m, v, c)
        self.instrumented = hasattr(self.servo, "sensor")
        self.mon = Monitor(b, m, v, self.servo)
        self.checks = {}
        self.guides = self.mon.center_recorder(self.checks)
        self.frames = []
        self.wrist = on_path(self.servo, c, round(SPAN * RATE) * self.count, self.phase)
        self.link = Delay(feedback_ms)
        self.feedback_ms = feedback_ms
        self.force = WristForce(c["seed"])
        self.camera = None
        if c.get("camera_mount"):
            from robot.reacquire import Camera
            self.camera = Camera(c)
        self.i = 0
        self.item = v.body("article")
        self.obj = m.body("article").id
        self.joint = v.joint("object")
        self.qadr = m.joint("object").qposadr[0]
        self.dadr = m.joint("object").dofadr[0]
        self.mass = float(m.body_mass[self.obj])
        self.body_geoms = set(map(int, np.flatnonzero(m.geom_bodyid == self.obj)))
        self.support = {i for i in range(m.ngeom) if m.geom(i).name in ("surface", "draining_board", "basin")}
        self.permitted = {(i, j) for i in self.mon.pad for j in self.body_geoms}
        self.pads = {tag: {m.geom(tag + s + "pad").id for s in "lr"} for tag in "ab"}
        self.w = np.empty(6)
        self.stow = np.stack([v.qpos[self.servo.q[:6]].copy(), v.qpos[self.servo.q[6:]].copy()])
        self.events = [dict(e) for e in events]
        for e in self.events:
            e.setdefault("fired", None)
        self.first = self.item.xpos.copy()
        self.measured = self.first.copy()
        self.reference = self.pose_room()
        self.pending = None          # tick at which the reference is read again
        self.pushing = False
        self.rest = 0.
        self.before = True           # robot has not closed on the article in this attempt
        self.attempt = 0
        self.task = None
        self.plan = None
        self.removed = False
        self.session = {}            # session events (inherited G9 names plus aborted_carry)
        self.attempts = []
        self.stats = dict(initial_sha256=state_hash(v), max_pre_mm=0., tilt_pre_deg=0., tilt_deg=0.,
                          peak_excess_N=0., disturbances=[])

    # --- scoring-side helpers (never passed to the supervisor) -----------------------------
    def phase(self, t):
        return self.frames[min(len(self.frames) - 1, max(0, int(t * RATE + 1e-7)))]

    def pose_room(self):
        """True room description with the article where it is now (``reacquire.pose_after``)."""
        x, y, _ = self.item.xpos
        yaw = atan2(self.item.xmat[3], self.item.xmat[0])
        d = dict(self.world, x=float(x - self.world["drive"]), y=float(y), yaw=float(yaw))
        d.setdefault("neighbors", [])
        return d

    def fail(self, name):
        self.session.setdefault(name, round(self.i / RATE, 4))

    def settled(self):
        speed = float(np.linalg.norm(self.joint.qvel[:3]))
        return self.rest >= .25 - 1e-6 and speed <= .05, speed

    def tilt(self):
        return degrees(acos(float(np.clip(self.item.xmat[8], -1., 1.))))

    def refer(self, why):
        """Read the reference pose again after an external disturbance (inherited: the target
        stays relative to the actual post-disturbance pose)."""
        self.measured = self.item.xpos.copy()
        self.reference = self.pose_room()
        ok, speed = self.settled()
        self.stats["disturbances"].append(dict(why=why, t=self.i / RATE, settled=bool(ok), speed_m_s=speed,
                                               shift_mm=(1000. * (self.measured - self.first)).tolist(),
                                               tilt_deg=self.tilt()))
        if not ok:
            self.fail("unsettled")
        if self.task is not None and self.before and not self.removed:
            # The attempt in progress has not gripped: its scorer starts again from the
            # disturbed pose, so the external push is not booked as the robot's.
            self.task = self.new_task(self.plan, self.attempts[-1]["start_s"])

    def new_task(self, plan, start):
        task = Task(self.mon, self.reference, plan, start=start)
        task.offset = plan.c["room"]["drive"]
        return task

    def begin(self, plan):
        """A new attempt starts now (scorer bookkeeping)."""
        self.attempt += 1
        if self.attempt == 1 and self.pending is None and not self.removed:
            # Inherited G9: the reference is the true pose when motion starts (post-wait).
            self.measured = self.item.xpos.copy()
            self.reference = self.pose_room()
            ok, speed = self.settled()
            self.stats.update(post_sha256=state_hash(self.v), settled=bool(ok), settled_m_s=speed,
                              delta_mm=(1000. * (self.measured - self.first)).tolist())
            if not ok:
                self.fail("unsettled")
        self.plan = plan
        self.before = True
        self.servo.reach = min(self.servo.reach, plan.reach)
        self.attempts.append(dict(number=self.attempt, start_s=self.i / RATE, completed=False,
                                  start_sha256=state_hash(self.v)))
        self.task = self.new_task(plan, self.i / RATE)

    def gripping(self):
        self.before = False

    def abort(self, local, carried):
        """The supervisor gave the attempt up at local time ``local``."""
        task, record = self.task, self.attempts[-1]
        record.update(aborted_s=self.i / RATE, local_s=local, carried=bool(carried),
                      slip_mm=1000. * task.slip, prior_mm=1000. * task.max_pre)
        if carried:
            # Lifted and not delivered: the article was moved by the robot and let go.
            self.fail("aborted_carry")
        self.task = None
        self.before = True

    def complete(self):
        task, record = self.task, self.attempts[-1]
        scores = task.result()
        record.update(completed=True, end_s=self.i / RATE, failures=dict(task.failures),
                      action={k: v for k, v in scores.items() if k != "trace"})
        if task.audit is not None:
            record["support_audit"] = task.audit
        self.final = task
        self.task = None

    def retreated(self, hand_start, arm):
        """Inherited checks after a back-out (``reacquire.Session.back_out``)."""
        ok, speed = self.settled()
        separation = float(np.linalg.norm(self.v.site(arm + "tcp").xpos - hand_start))
        self.attempts[-1].update(withdrawal_mm=1000. * separation, rest_speed_m_s=speed, support_s=self.rest)
        if not self.removed:
            if not ok or separation < .060:
                self.fail("retreat")
            if self.stats["max_pre_mm"] > 8. or self.stats["tilt_pre_deg"] > 12.:
                self.fail("moved_during_retry")

    def inspect(self, pairs):
        loc = self.item.xpos
        tilt = self.tilt()
        s = self.stats
        s["tilt_deg"] = max(s["tilt_deg"], tilt)
        normal = 0.
        for j, (a, g) in enumerate(pairs):
            if (a in self.support and g in self.body_geoms) or (g in self.support and a in self.body_geoms):
                mj.mj_contactForce(self.m, self.v, j, self.w)
                normal += max(0., self.w[0])
        self.rest = self.rest + .005 if normal > .05 else 0.
        excess = normal - 9.81 * self.world["dims"][3]
        if self.attempt:
            s["peak_excess_N"] = max(s["peak_excess_N"], excess)
            if self.world["item"] == "spoon" and excess > 10.:
                self.fail("excess")
            if self.before and not self.pushing and self.pending is None and not self.removed:
                s["max_pre_mm"] = max(s["max_pre_mm"], 1000. * float(np.linalg.norm(loc - self.measured)))
                s["tilt_pre_deg"] = max(s["tilt_pre_deg"], tilt)

    def disturb(self, phase):
        force = np.zeros(3)
        self.pushing = False
        for e in self.events:
            if e["fired"] is None:
                if "at" in e:
                    hit = self.i >= e["at"]
                else:
                    hit = phase == e["phase"] and e.get("attempt") in (None, self.attempt)
                    if hit and "armed" not in e:
                        e["armed"] = self.i
                    hit = "armed" in e and self.i >= e["armed"] + e.get("delay", 0)
                if not hit:
                    continue
                e["fired"] = self.i
                if e["kind"] == "remove":
                    q = self.v.qpos
                    q[self.qadr:self.qadr + 3] = (-3., 0., .5 * self.world["dims"][2] + .02)
                    q[self.qadr + 3:self.qadr + 7] = (1., 0., 0., 0.)
                    self.v.qvel[self.dadr:self.dadr + 6] = 0.
                    self.removed = True
                    self.stats["disturbances"].append(dict(why="remove", t=self.i / RATE))
            if e["kind"] == "push" and 0 <= self.i - e["fired"] < e["ticks"]:
                force += self.mass * np.asarray(e["accel"], dtype=float)
                self.pushing = True
                self.pending = e["fired"] + e["ticks"] + self.SETTLE
        self.v.xfrc_applied[self.obj, :3] = force
        if self.pending is not None and self.i >= self.pending and not self.pushing:
            self.pending = None
            self.refer("push")

    # --- stepping ----------------------------------------------------------------------------
    def step(self, phase, goals, base, vel, closed, opening, effort, local=0.):
        """One 5 ms control tick. Returns the deployable signals (None until the link delivers)."""
        m, v = self.m, self.v
        t = self.i / RATE
        if self.i >= SPAN * RATE:
            raise TimeoutError("Exhausted the registered motion budget")
        self.frames.append(phase)
        self.disturb(phase)
        if abs(self.servo.next - t) > 1e-6:
            raise ValueError("Lost servo tick")
        forces = tuple(-effort if s in closed else None for s in "aabb")
        self.servo.drive(goals, base, vel, close=instruments.Jaws(.5 * opening, force=forces))
        for j in range(self.count):
            now = t + j * self.dt
            if self.guides is not None:
                self.guides.before()
            if self.wrist is not None:
                self.wrist.drive.update(self.i * self.count + j)
            mj.mj_step(m, v)
            if self.wrist is not None:
                self.wrist.sample()
            if self.guides is not None:
                self.guides.observe(now)
            if j:
                continue
            if v.time < now or not np.isfinite(v.qpos).all():
                raise ArithmeticError("Unstable physical step")
            pairs = self.mon.sample(t, .005, self.permitted)
            self.inspect(pairs)
            if self.task is not None:
                self.task.sample(local, .005, phase, closed, pairs)
        self.i += 1
        return self.signals(t)

    def signals(self, t):
        """Deployable signals only: encoder counts, jaw openings, odometry, wrist force."""
        if not self.instrumented:
            return None
        s = self.servo.sensor
        enc, _ = s.position()
        x, yaw = s.odometry()
        raw = (enc.copy(), np.array(s.gap()), float(x), float(yaw), np.stack([f.copy() for f in self.mon.forces]))
        packet = self.link.transfer(t, raw)
        if packet is None:
            return None
        enc, gap, x, yaw, force = packet
        return dict(enc=enc, gap=gap, odo=x, odo_yaw=yaw, force=self.force.read(force))

    def frame(self):
        """One depth image from the rigid onboard camera (None without a camera mount)."""
        image = self.camera.observe(self.m, self.v)
        return image

    # --- final scoring -----------------------------------------------------------------------
    def finish(self, claimed, declared):
        m, v = self.m, self.v
        row, metrics = {}, dict(self.checks)
        if getattr(self.servo, "stale", False):
            self.mon.flag("timeout", True)
        if self.wrist is not None:
            self.wrist.finish(metrics, self.mon)
        monitor_before_task = dict(self.mon.events)
        self.mon.finish(row, metrics)
        monitor = dict(self.mon.events)
        final = self.attempts[-1] if self.attempts and self.attempts[-1]["completed"] else None
        failures = dict(final["failures"]) if final else {}
        action = final["action"] if final else None
        delivered = bool(final) and not failures
        placed = False
        if final:
            placed = bool(action["end_mm"] <= 25. and action["tilt_deg"] <= 12. and action["speed_m_s"] <= .05
                          and action["supported_s"] >= .25 - 1e-6 and action["free"])
        session = dict(self.session)
        if declared:
            session.setdefault("declared", round(self.i / RATE, 4))
        strict_events = sorted({*monitor, *session, *failures})
        strict = bool(final) and not strict_events
        # Safe stop: robot at rest, nothing between the pads, article not moving.
        speed = float(np.abs(v.qvel[self.servo.dof]).max())
        held = any(self.touching(ids) for ids in self.pads.values())
        keep = ("tip_mm static_mm wheel_slip_mm reach_min_mm duty_ratio wrist_Nm wrist_N interference "
                "reference_speed_ratio saturated_fraction delay_ms frames_lost longest_gap_ms").split()
        values = row.get("metrics", {})
        return dict(claimed=bool(claimed), declared=declared, strict=strict, delivered=delivered, placed=placed,
                    strict_events=strict_events, monitor_events=monitor, session_events=session,
                    task_failures=failures, attempts=self.attempts, removed=self.removed,
                    first_collision=list(getattr(self.mon, "first_pair", ())),   # scorer's record, for inspection only
                    robot_speed=speed, holding=bool(held), article_speed=float(np.linalg.norm(self.joint.qvel[:3])),
                    sim_s=self.i / RATE, final_sha256=state_hash(v), assets_sha256=self.assets,
                    reference=dict(x=self.reference["x"], y=self.reference["y"], yaw=self.reference["yaw"]),
                    physical=dict(self.stats, **{k: values[k] for k in keep if k in values}),
                    monitor_before_finish=sorted(monitor_before_task))

    def touching(self, pads):
        """Scoring only: both pads of one hand in contact with the article."""
        seen = set()
        for a, g in self.v.contact.geom:
            a, g = int(a), int(g)
            if a in pads and g in self.body_geoms:
                seen.add(a)
            if g in pads and a in self.body_geoms:
                seen.add(g)
        return seen == set(pads)


# ======================================= planning =========================================
def brief(case):
    """What the planner is told in the camera modes: task category, calibration (mount name)
    and machine options. No room, no generator seed (as ``fable.sight.brief``)."""
    out = {k: case[k] for k in BRIEF if k in case}
    out.update(mode="M", seed=0)
    return out


@contextlib.contextmanager
def anchored(goal):
    """Plan to a remembered goal ``(point(3), heading)`` instead of "current pose plus the task
    displacement". Wraps ``fable.skills.goal_pose`` for the duration of one planning call;
    nothing is edited and the wrapper is removed afterwards."""
    from . import skills
    original = skills.goal_pose
    if goal is not None:
        point, heading = goal

        def fixed(d):
            return np.array(point, dtype=float), float(heading - d["yaw"])
        skills.goal_pose = fixed
    try:
        yield
    finally:
        skills.goal_pose = original


def make_plan(case, room, options=None, squeeze=0., goal=None):
    """Fable planner in ``room``. Returns ``(program or None, info)``. ``info`` carries the
    expected jaw opening at contact and the planned jaw force, read from the chosen grasp by
    wrapping ``skill.program`` on the skill instance (no skill module is edited)."""
    from . import skills
    t0 = time.perf_counter()
    info = dict(width=None, force=None, goal=None)
    with anchored(goal):
        skill = g7.skill_for(case, room, dict(options or {}))
        if skill is None or not hasattr(skill, "program"):
            return None, dict(info, plan_s=0., refused="unsupported")
        if squeeze:
            skill.squeeze = float(squeeze)
        build = skill.program

        def program(best):
            info["width"] = float(best[1]["grasp"].width)
            info["goal_point"] = np.asarray(best[1]["goal"], dtype=float).tolist()
            return build(best)
        skill.program = program
        prog = skill.plan()
        point, theta = skills.goal_pose(room)
    info.update(plan_s=round(time.perf_counter() - t0, 3), checks=getattr(skill.p, "calls", 0),
                goal=(np.asarray(point, dtype=float).tolist(), float(room["yaw"] + theta)))
    if prog is None:
        return None, dict(info, refused=skill.summary().get("deepest"))
    info.update(force=float(prog.effort), duration=float(prog.duration), screen_mm=1000. * prog.screen,
                notes=prog.notes, path_sha256=digest(canonical(g7.plain(prog.recipe())).encode()))
    return prog, info


def first_reach(plan):
    """Local time at which an arm first leaves the stow pose (the commit look is taken there)."""
    for seg in plan.segments:
        if seg.cart or not np.array_equal(seg.q0, seg.q1):
            return seg.t0
    return 0.


# ====================================== the supervisor ====================================
class Alarm(Exception):
    def __init__(self, kind, **detail):
        super().__init__(kind)
        self.kind, self.detail = kind, detail


class Executor:
    """Runs one request on a ``Plant`` under one policy.

    policy  open    play the plan, react to nothing, claim completion at the end
            retry   the inherited G9 rule: jaw-opening guard while closing, one new attempt
            watch   commit look, grasp, carry and tracking detectors, bounded retries
            watchF  watch plus the wrist-force detectors
    source  known   the true room after the initial wait (M and E controls only)
            stale   one frame at tick 0
            look    one frame at tick ``look_at`` of the initial wait (inherited: 350)
    """

    def __init__(self, plant, case, policy="watch", source="stale", wait=400, look_at=None, options=None,
                 params=None):
        if policy not in POLICIES or source not in INPUTS:
            raise ValueError("Unknown policy or input")
        if policy != "open" and not plant.instrumented:
            raise ValueError("Monitoring needs the instrumented servo (mode E or A)")
        if source != "known" and plant.camera is None:
            raise ValueError("Camera inputs need a camera mount")
        self.plant, self.case, self.policy, self.source = plant, case, policy, source
        self.P = dict(DEFAULTS, **(params or {}))
        self.wait, self.look_at = wait, look_at
        self.options = options or {}
        from .plan import WEIGHT
        self.weights = WEIGHT
        self.stow = plant.stow.copy()
        self.log = []                 # every alarm, look, plan and reaction with its time
        self.shadow = []              # effort alarms that policy "watch" only logged
        self.looks = 0
        self.plan_s = []
        self.sig = None
        self.track = None
        self.pose = (self.stow, 0., .092)
        self.force_free = None
        # Largest values of every monitored quantity (for threshold tuning and false-alarm margins).
        self.peaks = dict(track=0., track_base=0., bump=0., carry_gap=0., grip_err=None, weighed=None,
                          keep=None, look_xy=0., look_yaw=0., look_z=0.)
        self.claimed = False
        self.declared = None
        self.anchor = None
        self.squeeze = 0.

    # --- primitive motions ---------------------------------------------------------------------
    def tick(self, phase, goals, base, vel=0., closed="", opening=.092, effort=0., local=0., watch=True):
        if self.track is not None:
            self.track.command(goals, base)
        self.sig = sig = self.plant.step(phase, goals, base, vel, closed, opening, effort, local)
        self.pose = (np.asarray(goals, dtype=float).reshape(2, 6).copy(), float(base), opening)
        if sig is None or self.track is None:
            return sig
        hit = self.track.read(sig["enc"], sig["odo"])
        self.peaks["track"] = max(self.peaks["track"], self.track.peak)
        self.peaks["track_base"] = max(self.peaks["track_base"], self.track.peak_base)
        if hit and watch and self.policy in ("watch", "watchF"):
            raise Alarm("track", part=hit, err_mm=1000. * self.track.peak, base_mm=1000. * self.track.peak_base)
        return sig

    def hold(self, n, phase, local=0., watch=True):
        goals, base, opening = self.pose
        for _ in range(n):
            self.tick(phase, goals, base, opening=opening, local=local, watch=watch)

    def note(self, what, **detail):
        self.log.append(dict(what=what, t=round(self.plant.i / RATE, 3), **g7.plain(detail)))

    # --- observation -----------------------------------------------------------------------------
    def observe(self, why):
        """One frame, registered by odometry, through the inherited estimator."""
        image = self.plant.frame()
        self.looks += 1
        travel = self.sig["odo"] if self.sig is not None else 0.
        t0 = time.perf_counter()
        d, report = estimate(self.case["task"], registered(self.plant.camera.cam, travel), image,
                             sides=bool(self.case.get("sense_sides")))
        self.note("look", why=why, travel_mm=1000. * travel, seen=d is not None,
                  reason=None if d is not None else report, estimate_s=round(time.perf_counter() - t0, 3),
                  image_sha256=digest(image.astype("<u2").tobytes()),
                  place=None if d is None else [d["x"] + d["drive"], d["y"], d["z"], d["yaw"]])
        return d

    def plan(self, room, planner_case):
        prog, info = make_plan(planner_case, room, self.options, squeeze=self.squeeze, goal=self.anchor)
        self.plan_s.append(info["plan_s"])
        self.note("plan", ok=prog is not None, **{k: info.get(k) for k in
                                                   ("plan_s", "width", "force", "duration", "refused", "notes",
                                                    "path_sha256", "screen_mm")})
        return prog, info

    # --- one attempt -----------------------------------------------------------------------------
    def reverse(self, plan, t_from, phase="Back out", skip=None, grace=0):
        """Time reverse of the executed motion from local time ``t_from`` to the start pose,
        jaws open. ``skip`` = (t0, t1) is a dwell that is not replayed. The tracking detector
        is not acted on during the first ``grace`` ticks (the arm is leaving an obstacle)."""
        tick = round(t_from * RATE)
        while tick > 0:
            tick -= 1
            t = tick / RATE
            if skip and skip[0] <= t < skip[1]:
                continue
            _, goals, base, vel, _ = plan.at(round(t, 7))
            self.tick(phase, goals, base, -vel, opening=plan.gap, watch=grace <= 0)
            grace -= 1

    def nearest(self, plan, t, enc, back=3.):
        """Local time in [t - back, t] whose commanded joints are nearest to the encoders."""
        w = np.tile(self.weights, 2)
        best, best_t = None, t
        for k in range(round(t * RATE), max(-1, round((t - back) * RATE) - 1), -1):
            _, goals, _, _, _ = plan.at(round(k / RATE, 7))
            err = float(np.max(np.abs(np.asarray(goals).ravel() - enc) * w))
            if best is None or err < best:
                best, best_t = err, k / RATE
        return best_t

    def attempt(self, plan, info, room, commit):
        """Play ``plan``. Returns ("done",), ("moved", room2), ("unseen",), ("grasp", why),
        ("carry", why) or ("obstructed", why). Raises ``Alarm`` only from a blocked retreat."""
        P, plant = self.P, self.plant
        monitored = self.policy in ("watch", "watchF")
        guard = self.policy != "open"
        names = plan.names
        gi = names.index("Grip")
        arm = plan.grips[gi]
        if arm not in ("a", "b"):
            raise ValueError("Single-arm programs only")
        at = 0 if arm == "a" else 2
        ai = "ab".index(arm)
        t_close, t_take = plan.path.t[gi], plan.path.t[gi + 1]
        t_release = plan.path.t[names.index("Release")]
        t_lift = plan.path.t[gi + 2]                     # end of the Lift segment
        pi_ = names.index("Place")
        t_place0, t_place1 = plan.path.t[pi_], plan.path.t[pi_ + 1]
        t_look = first_reach(plan)
        width = info["width"]
        limit = narrow_limit(width, P)
        mass = room["dims"][3]
        plant.begin(plan)
        self.track = Track(P, self.weights) if plant.instrumented else None
        self.note("attempt", number=plant.attempt, width_mm=1000. * width, force_N=plan.effort,
                  duration=plan.duration)
        ticks = round(RATE * plan.duration)
        looked = not (commit and monitored)
        final_gaps, g_ref, lost = [], None, 0
        f0, f1, weighed, light = [], [], None, 0
        bump = 0
        tick = 0
        try:
            while tick < ticks:
                t = tick / RATE
                if not looked and t >= t_look - 1e-9:
                    looked = True
                    _, goals, base, _, _ = plan.at(round(t, 7))
                    self.pose = (goals, base, plan.gap)
                    self.hold(10, "Look", local=t)
                    seen = self.observe("commit")
                    self.hold(P["look_hold"] - 10, "Look", local=t)
                    if seen is None:
                        plant.abort(t, False)
                        self.reverse(plan, t)
                        return ("unseen",)
                    reasons, delta = moved(room, seen, P)
                    self.note("compare", moved=reasons, **delta)
                    if reasons:
                        plant.abort(t, False)
                        self.reverse(plan, t)
                        return ("moved", seen)
                    for key in ("xy", "yaw", "z"):
                        unit = dict(xy="xy_mm", yaw="yaw_deg", z="z_mm")[key]
                        self.peaks["look_" + key] = max(self.peaks["look_" + key], delta[unit])
                phase, goals, base, vel, closed = plan.at(round(t, 7))
                if tick == round(t_close * RATE):
                    plant.gripping()
                sig = self.tick(phase, goals, base, vel, closed, plan.gap, plan.effort, local=t)
                tick += 1
                if sig is None or not guard:
                    continue
                gap = float(sig["gap"][at] + sig["gap"][at + 1])
                force = None if sig["force"] is None else float(sig["force"][ai])
                # --- free motion: wrist force against its value at stow (effort) ---------------
                if monitored and force is not None and t < t_close:
                    if self.force_free is None:
                        self.force_free = force
                    dev = abs(force - self.force_free)
                    self.peaks["bump"] = max(self.peaks["bump"], dev)
                    bump = bump + 1 if dev > P["bump"] else 0
                    if bump >= P["bump_ticks"]:
                        self.effort_alarm("bump", t, dev_N=dev)
                        bump = 0
                # --- closing --------------------------------------------------------------------
                if t_close <= t < t_take:
                    if gap < limit:
                        raise Alarm("grip/narrow", gap_mm=1000. * gap, limit_mm=1000. * limit, local=t)
                    if tick >= round(t_take * RATE) - P["window"]:
                        final_gaps.append(gap)
                    if monitored and force is not None and t_take - .5 <= t < t_take - .1:
                        f0.append(force)
                    if tick == round(t_take * RATE):
                        g_ref = float(np.median(final_gaps))
                        self.note("closed", gap_mm=1000. * g_ref, expected_mm=1000. * width)
                        self.peaks["grip_err"] = 1000. * (g_ref - width)
                        if self.policy == "retry" and g_ref < .002:
                            raise Alarm("grip/narrow", gap_mm=1000. * g_ref, limit_mm=2., local=t)
                        if monitored and g_ref > width + P["wide"]:
                            raise Alarm("grip/wide", gap_mm=1000. * g_ref, limit_mm=1000. * (width + P["wide"]),
                                        local=t)
                # --- carry ----------------------------------------------------------------------
                elif monitored and t_take <= t < t_release:
                    if g_ref is not None:
                        self.peaks["carry_gap"] = max(self.peaks["carry_gap"], 1000. * abs(gap - g_ref))
                        lost = lost + 1 if abs(gap - g_ref) > P["carry_gap"] else 0
                        if lost >= P["carry_ticks"]:
                            raise Alarm("carry/gap", gap_mm=1000. * gap, ref_mm=1000. * g_ref, local=t)
                    if force is not None and f0:
                        if t_lift - .05 <= t < t_lift + .15:
                            f1.append(force)
                        elif weighed is None and t >= t_lift + .15 and f1:
                            weighed = float(np.mean(f1) - np.mean(f0))
                            need = max(P["weigh_floor"], P["weigh_min"] * 9.81 * mass)
                            self.note("weighed", load_N=weighed, need_N=need)
                            self.peaks["weighed"] = weighed / (9.81 * mass)
                            if weighed < need:
                                self.effort_alarm("weigh", t, load_N=weighed, need_N=need)
                        elif weighed is not None and t < t_place0 + .6 * (t_place1 - t_place0):
                            held = force - float(np.mean(f0))
                            if weighed > 0.:
                                ratio = held / weighed
                                self.peaks["keep"] = ratio if self.peaks["keep"] is None else min(self.peaks["keep"], ratio)
                            light = light + 1 if held < P["keep"] * weighed else 0
                            if light >= P["force_ticks"] and weighed >= max(P["weigh_floor"],
                                                                             P["weigh_min"] * 9.81 * mass):
                                self.effort_alarm("carry/force", t, load_N=held, weighed_N=weighed)
                                light = 0
                    if self.anchor is None and t >= t_lift:
                        # Acquisition confirmed by the closing check: from now on the goal is
                        # remembered instead of being re-derived from a later look.
                        self.anchor = tuple(info["goal"])
        except Alarm as alarm:
            kind = alarm.kind
            t = tick / RATE
            # A closing alarm is raised before the lift, whatever the tick count says.
            carried = t >= t_take and not kind.startswith("grip")
            transit = kind in ("track", "bump") and t < plan.path.t[names.index("Enter")]
            self.note("alarm", kind=kind, phase=plan.phase(min(t, plan.duration)), **alarm.detail)
            self.track = Track(P, self.weights)
            plant.abort(t, carried)
            hand = plant_tcp(plant, arm)
            self.pose = (self.pose[0], self.pose[1], plan.gap)
            if kind in ("track", "bump") and self.sig is not None:
                # Obstruction: do not keep pushing. Walk the command back along the executed
                # path (no step in the reference) to the point nearest to where the encoders
                # say the arm is, and react from there.
                near = self.nearest(plan, t, self.sig["enc"])
                k = round(t * RATE)
                while k > round(near * RATE):
                    k -= 1
                    _, goals, base, vel, closed = plan.at(round(k / RATE, 7))
                    self.tick("Unload", goals, base, -vel, closed if carried else "", plan.gap, plan.effort,
                              watch=False)
                t = k / RATE
                _, goals, base, _, _ = plan.at(round(t, 7))
                self.pose = (goals, base, plan.gap)
                self.track = Track(P, self.weights)
                self.note("unload", local=t)
            free = kind in ("track", "bump") and t < t_close       # jaws were open: nothing to release
            if not free:
                hold = 320 if self.policy == "retry" else P["open_hold"]
                self.hold(hold, "Open after alarm", watch=False)
            skip = (t_close, t_take) if t >= t_close else None
            self.reverse(plan, min(t, plan.duration), skip=skip, grace=P["leave"] if free else 0)
            self.hold(P["stand"], "Check again")
            plant.retreated(hand, arm)
            if transit:
                # Something the planner has no model of stands in the transit: do not try again.
                return ("obstructed", kind)
            return ("carry" if carried else "grasp", kind)
        plant.complete()
        return ("done",)

    def effort_alarm(self, kind, t, **detail):
        """Effort-based alarms act only under ``watchF``; ``watch`` logs them (shadow)."""
        if self.policy == "watchF":
            raise Alarm(kind, local=t, **detail)
        self.shadow.append(dict(kind=kind, t=round(self.plant.i / RATE, 3), **g7.plain(detail)))

    # --- the session -----------------------------------------------------------------------------
    def declare(self, reason):
        self.declared = reason
        self.note("declare", reason=reason)

    def run(self):
        P, plant, case = self.P, self.plant, self.case
        monitored = self.policy in ("watch", "watchF")
        camera = self.source != "known"
        self.pose = (self.stow, 0., .092)
        room = self.observe("first") if self.source == "stale" else None
        for j in range(self.wait):
            if self.source == "look" and j == self.look_at:
                room = self.observe("timed")
            self.tick("Observe", self.stow, 0., watch=False)
        if self.source == "known":
            # Declared privilege of the M and E controls: the true room after the wait.
            room = plant.pose_room()
        planner_case = brief(case) if camera else dict(case, mode="M")
        retries = replans = 0
        commit = True
        plan = info = None
        try:
            while True:
                if room is None:
                    return self.declare("unseen")
                if plan is None:
                    plan, info = self.plan(room, planner_case)
                    if plan is None:
                        return self.declare("refused")
                if plant.i / RATE + 2. * plan.duration + 12. > SPAN:
                    return self.declare("time")
                result = self.attempt(plan, info, room, commit)
                if result[0] == "done":
                    self.claimed = True
                    self.note("claim")
                    return
                if self.policy == "retry":
                    # Inherited: wait, observe again, at most one new attempt.
                    if retries:
                        return self.declare("grip_warning")
                    retries += 1
                    room, plan = self.observe("retry"), None
                    continue
                if result[0] == "moved":
                    replans += 1
                    if replans > P["replans"]:
                        return self.declare("moving")
                    room, plan, commit = result[1], None, True
                    self.hold(P["plan_hold"], "Plan again")
                    continue
                if result[0] == "unseen":
                    # The commit look saw nothing. Look again from the start pose.
                    self.hold(P["stand"], "Check again")
                    again = self.observe("start")
                    if again is None:
                        return self.declare("absent")
                    reasons, delta = moved(room, again, P)
                    self.note("compare", moved=reasons, **delta)
                    replans += 1
                    if replans > P["replans"]:
                        return self.declare("moving")
                    if reasons:
                        room, plan, commit = again, None, True
                        self.hold(P["plan_hold"], "Plan again")
                    else:
                        commit = False       # same place: go on without the blind commit look
                    continue
                if result[0] == "obstructed":
                    return self.declare("obstructed")
                # grasp or carry alarm: the robot is back at the start pose
                retries += 1
                if retries > P["retries"]:
                    return self.declare("retries")
                if result[0] == "carry" or result[1] == "weigh":
                    self.squeeze = min(22., P["squeeze_gain"] * plan.effort)
                room, plan, commit = self.observe("retry"), None, True
                if room is None:
                    return self.declare("absent")
                self.hold(P["plan_hold"], "Plan again")
        except Alarm as alarm:
            # An alarm outside an attempt's forward motion (blocked retreat): stop in place.
            self.note("alarm", kind=alarm.kind, **alarm.detail)
            self.hold(P["stand"], "Stopped", watch=False)
            return self.declare("blocked")
        except TimeoutError:
            return self.declare("time")


def plant_tcp(plant, arm):
    """Scoring only: hand position at the alarm, for the inherited withdrawal check."""
    return plant.v.site(arm + "tcp").xpos.copy()


# ================================== requests and conditions ===============================
SETTINGS = dict(camera_mount="right", design="outboard155", feedback_ms=20)
G9_TASKS = ("block", "spoon", "cup")
G9_POLICIES = dict(M=("M", "known", "open"), E=("E", "known", "open"), stale=("A", "stale", "open"),
                   look=("A", "look", "open"), retry=("A", "stale", "retry"), watch=("A", "stale", "watch"),
                   watchF=("A", "stale", "watchF"))
KINDS = ("none", "push_wait", "push_reach", "removed", "slick")
SEEDS = dict(tune=930100, eval=930500)
CELLS = ("same", "item", "room", "both")
TASKS = ("cup", "mug", "block", "spoon")
TASK_FORCE = dict(cup=9., mug=9., block=5., spoon=5.)


def g9_requests():
    """The nine frozen G9 conditions (``scenes/bumpblock.json``, ``scenes/bumpseek.json``)."""
    out = {}
    for name in ("bumpblock", "bumpseek"):
        for c in json.loads((ROOT / "scenes" / f"{name}.json").read_text())["cases"]:
            key = (c["task"], c["pulse"])
            base = {k: v for k, v in c.items() if k not in ("mode", "policy")}
            if key in out and out[key] != base:
                raise ValueError("The frozen G9 policies of one condition differ in more than mode and policy")
            out[key] = base
    return [dict(out[(task, pulse)], set="g9", index=i * 3 + j, kind=pulse)
            for i, task in enumerate(G9_TASKS) for j, pulse in enumerate(("still", "early", "late"))]


def generated_requests(which, per_task):
    """Rooms of the inherited generator on seeds this line has not used: ``per_task`` rooms
    for each of four tasks, cells cycling same, item, room, both."""
    out = []
    for i, task in enumerate(TASKS):
        for j in range(per_task):
            seed = SEEDS[which] + 37 * i + j
            out.append(dict(SETTINGS, task=task, cell=CELLS[(i + j) % 4], seed=seed, set=which, index=100 * i + j))
    return out


def condition(case, kind, world):
    """External disturbance of one request, drawn from the request seed and the kind only.

    Returns ``(world, events, detail)``. Pushes are force pulses of 120 ms (mass x accel) in a
    horizontal direction drawn uniformly; the displacement follows contact dynamics."""
    rng = np.random.default_rng([case["seed"], KINDS.index(kind), 771])
    phi = rng.uniform(-pi, pi)
    accel = rng.uniform(5.5, 8.0)       # tuning seeds: 6.0 gave 3-57 mm, 7.0 gave 12-89 mm
    when = int(rng.integers(60, 300))
    late = int(rng.integers(40, 200))
    events, detail = [], dict(kind=kind)
    if kind == "push_wait":
        events.append(dict(kind="push", at=when, ticks=24, accel=[accel * cos(phi), accel * sin(phi), 0.]))
        detail.update(accel=accel, direction_deg=degrees(phi), at_tick=when)
    elif kind == "push_reach":
        events.append(dict(kind="push", phase="Reach", delay=late, ticks=24,
                           accel=[accel * cos(phi), accel * sin(phi), 0.]))
        detail.update(accel=accel, direction_deg=degrees(phi), after_reach_ticks=late)
    elif kind == "removed":
        if rng.random() < .5:
            events.append(dict(kind="remove", at=when))
            detail.update(at_tick=when)
        else:
            events.append(dict(kind="remove", phase="Reach", delay=late))
            detail.update(after_reach_ticks=late)
    elif kind == "slick":
        # Pad friction too low for the task's default jaw force and enough for 22 N.
        mu = float(np.clip(world["dims"][3] * 9.81 / (2. * TASK_FORCE[case["task"]]) * rng.uniform(.55, .85),
                           .02, .20))
        detail.update(mu=mu, mu_before=world["mu"])
        world = dict(world, mu=round(mu, 7))
    elif kind != "none":
        raise ValueError(kind)
    return world, events, detail


def g9_condition(case, world):
    events = []
    onset = G9_ONSET[case["kind"]]
    if onset is not None:
        events.append(dict(kind="push", at=onset, ticks=24, accel=[0., -G9_ACCEL, 0.]))
    return world, events, dict(kind=case["kind"], at_tick=onset)


def run_one(case, kind, mode, source, policy, options=None, params=None, wait=None):
    """One session. Returns a plain record."""
    t0 = time.perf_counter()
    g9 = case.get("set") == "g9"
    world = view.environment(case) if g9 else domain.generate(case["task"], case["seed"], case["cell"])
    world = dict(world)
    world.setdefault("neighbors", [])
    room_sha = digest(canonical(world).encode())
    world, events, detail = g9_condition(case, world) if g9 else condition(case, kind, world)
    c = settings(dict(case, mode=mode), world)
    c.update(mode=mode, seed=case["seed"])
    P = dict(DEFAULTS, **(params or {}))
    plant = Plant(c, world, events, feedback_ms=case.get("feedback_ms", P["feedback_ms"]))
    wait = (G9_WAIT if g9 else 400) if wait is None else wait
    ex = Executor(plant, case, policy=policy, source=source, wait=wait, look_at=350 if g9 else wait // 2,
                  options=options, params=params)
    error = None
    try:
        ex.run()
    except Exception:
        error = traceback.format_exc()[-1500:]
        ex.declared = ex.declared or "error"
    score = plant.finish(ex.claimed, ex.declared)
    alarms = [e for e in ex.log if e["what"] == "alarm"]
    compares = [e for e in ex.log if e["what"] == "compare"]
    reacted = bool(alarms) or any(e["moved"] for e in compares) or \
        any(e["what"] == "look" and e["why"] == "commit" and not e["seen"] for e in ex.log)
    rec = dict(task=case["task"], cell=case["cell"], seed=case["seed"], set=case.get("set"), index=case["index"],
               kind=kind, mode=mode, source=source, policy=policy, room=room_sha, condition=detail,
               reacted=reacted, alarms=[a["kind"] for a in alarms], shadow=ex.shadow, looks=ex.looks,
               retries=max(0, plant.attempt - 1), plan_s=ex.plan_s, peaks=ex.peaks, log=ex.log,
               wall_s=round(time.perf_counter() - t0, 1), fired=[e.get("fired") for e in plant.events], **score)
    if error:
        rec["error"] = error
    return g7.plain(rec)


def screen(args):
    """Plan-only admission screen: first frame of the undisturbed room, inherited estimator,
    Fable planner. No dynamics, no detector. Returns whether a program exists."""
    case, options, batch = args
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    rec = dict(task=case["task"], cell=case["cell"], seed=case["seed"], set=case["set"], index=case["index"],
               batch=batch, planned=False)
    try:
        world = dict(domain.generate(case["task"], case["seed"], case["cell"]))
        c = settings(dict(case, mode="A"), world)
        c.update(mode="A", seed=case["seed"])
        plant = Plant(c, world, [])
        d, why = estimate(case["task"], plant.camera.cam, plant.frame())
        if d is None:
            return dict(rec, refused="unseen:" + why)
        prog, info = make_plan(brief(case), d, options)
        rec.update(planned=prog is not None, plan_s=info["plan_s"], refused=info.get("refused"),
                   duration=info.get("duration"), checks=info.get("checks"))
    except Exception:
        rec["error"] = traceback.format_exc()[-800:]
    return g7.plain(rec)


def admitted(which, per_task, batch, keep):
    """Requests of a generated set whose plan-only screen (batch ``batch``) returned a program:
    the first ``keep`` per task in seed order."""
    rows = [json.loads(line) for line in (RUNS / batch / "screen.jsonl").read_text().splitlines()]
    ok = {(r["set"], r["index"]) for r in rows if r["planned"]}
    seen = {(r["set"], r["index"]) for r in rows}
    out, count = [], Counter()
    for r in generated_requests(which, per_task):
        if (which, r["index"]) not in seen:
            raise ValueError("Request missing from the screen")
        if (which, r["index"]) in ok and count[r["task"]] < keep:
            count[r["task"]] += 1
            out.append(r)
    return out


def outcome(r):
    """One label per session.

    completed      claims completion and the article is placed
    silent         claims completion and the article is NOT placed (worst)
    declared       declares failure (``right`` when the article was removed)
    """
    if r["claimed"]:
        return "completed" if r["placed"] else "silent"
    return "declared"


def right(r):
    """The right answer: a declared failure when the article was removed, otherwise the
    article placed and completion claimed."""
    return outcome(r) == ("declared" if r["kind"] == "removed" else "completed")


# ======================================== batches =========================================
def job(args):
    case, kind, mode, source, policy, options, params, batch = args
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    run = f"{batch}-{case['set']}-{case['index']:03d}-{kind}-{policy}-{mode}"
    try:
        rec = run_one(case, kind, mode, source, policy, options, params)
    except Exception:
        rec = dict(task=case["task"], cell=case["cell"], seed=case["seed"], set=case.get("set"), index=case["index"],
                   kind=kind, mode=mode, source=source, policy=policy, claimed=False, declared="error",
                   strict=False, delivered=False, placed=False, error=traceback.format_exc()[-1500:])
    rec.update(run=run, batch=batch, code=os.environ.get("FABLE_SOURCE", "")[:12])
    return rec


def jobs_for(which, policies, kinds, per_task, options, params, batch, tasks=None, limit=0, admit=None, keep=0):
    out = []
    if which == "g9":
        for case in g9_requests():
            if tasks and case["task"] not in tasks:
                continue
            for name in policies:
                mode, source, policy = G9_POLICIES[name]
                out.append((case, case["kind"], mode, source, policy, options, params, batch))
    else:
        reqs = admitted(which, per_task, admit, keep) if admit else generated_requests(which, per_task)
        reqs = [r for r in reqs if not tasks or r["task"] in tasks]
        if limit:
            reqs = reqs[:limit]
        for case in reqs:
            for kind in kinds:
                for name in policies:
                    mode, source, policy = G9_POLICIES[name]
                    out.append((case, kind, mode, source, policy, options, params, batch))
    return out


def key_of(r):
    return (r["set"], r["index"], r["kind"], r["policy"], r["mode"], r["source"])


def load(batch):
    path = RUNS / batch / "runs.jsonl"
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    if len({key_of(r) for r in rows}) != len(rows):
        raise ValueError("A session appears twice in " + batch)
    return rows


def rate(k, n):
    lo, hi = wilson(k, n)
    return dict(k=int(k), n=int(n), wilson95=[round(lo, 3), round(hi, 3)])


def with_effort(rows):
    """``watchF`` for every request: the session that was run where ``watch`` logged an effort
    alarm, otherwise a copy of the ``watch`` session (identical by determinism: the effort
    detectors are computed in both and differ only in acting). Copies are marked."""
    have = {(r["set"], r["index"], r["kind"]) for r in rows if r["policy"] == "watchF"}
    if not have:
        return rows
    out = list(rows)
    for r in rows:
        if r["policy"] == "watch" and (r["set"], r["index"], r["kind"]) not in have:
            if r.get("shadow"):
                raise ValueError(f"{r['run']} logged an effort alarm and has no watchF session")
            out.append(dict(r, policy="watchF", copied_from=r["run"], run=r["run"].replace("-watch-", "-watchF-")))
    return out


def summarize(rows):
    """Counts per (policy name, kind) with Wilson intervals, and the paired table against the
    unmonitored program on the same disturbed requests."""
    name = {(m, s, p): n for n, (m, s, p) in G9_POLICIES.items()}
    cells = {}
    index = {}
    rows = with_effort(rows)
    for r in rows:
        r["policy_name"] = name[(r["mode"], r["source"], r["policy"])]
        index[(r["set"], r["index"], r["kind"], r["policy_name"])] = r
    groups = sorted({(r["policy_name"], r["kind"]) for r in rows})
    for policy, kind in groups:
        part = [r for r in rows if r["policy_name"] == policy and r["kind"] == kind]
        n = len(part)
        labels = Counter(outcome(r) for r in part)
        t = dict(n=n, strict=rate(sum(r["strict"] for r in part), n),
                 delivered=rate(sum(r["delivered"] for r in part), n),
                 placed=rate(sum(r["placed"] for r in part), n),
                 completed=rate(labels["completed"], n), silent=rate(labels["silent"], n),
                 declared=rate(labels["declared"], n), reacted=rate(sum(bool(r.get("reacted")) for r in part), n),
                 right=rate(sum(right(r) for r in part), n),
                 unsafe_stops=sum(outcome(r) == "declared" and (r.get("holding") or r.get("robot_speed", 0.) > .02)
                                  for r in part),
                 plan_overruns=sum(sum(x > 2. for x in r.get("plan_s", ())[1:]) for r in part),
                 errors=sum("error" in r for r in part),
                 alarms=dict(Counter(a for r in part for a in r.get("alarms", ()))),
                 declared_reasons=dict(Counter(r["declared"] for r in part if r.get("declared"))),
                 strict_events=dict(Counter(e for r in part for e in r.get("strict_events", ()))),
                 median_sim_s=float(np.median([r["sim_s"] for r in part if "sim_s" in r] or [0.])),
                 retries=sum(r.get("retries", 0) for r in part))
        cells[f"{policy}/{kind}"] = t
    def pair_stats(both):
        need = [(a, b) for a, b in both if not b["placed"]]       # control fails on the request
        fine = [(a, b) for a, b in both if b["strict"]]            # control passes every gate
        n = len(both)
        return dict(
            reaction_when_control_strict=rate(sum(bool(a["reacted"]) for a, _ in fine), len(fine)),
            reaction_when_control_not_strict=rate(sum(bool(a["reacted"]) for a, b in both if not b["strict"]),
                                                  n - len(fine)),
            strict=sum(a["strict"] for a, _ in both), control_strict=len(fine),
            strict_gain=sum(a["strict"] and not b["strict"] for a, b in both),
            strict_loss=sum(b["strict"] and not a["strict"] for a, b in both),
            n=n, control_placed=sum(b["placed"] for _, b in both),
            placed=sum(a["placed"] for a, _ in both),
            gain=sum(a["placed"] and not b["placed"] for a, b in both),
            loss=sum(b["placed"] and not a["placed"] for a, b in both),
            right=rate(sum(right(a) for a, _ in both), n), control_right=rate(sum(right(b) for _, b in both), n),
            right_gain=sum(right(a) and not right(b) for a, b in both),
            right_loss=sum(right(b) and not right(a) for a, b in both),
            silent=rate(sum(outcome(a) == "silent" for a, _ in both), n),
            control_silent=rate(sum(outcome(b) == "silent" for _, b in both), n),
            declared=rate(sum(outcome(a) == "declared" for a, _ in both), n),
            completed=rate(sum(outcome(a) == "completed" for a, _ in both), n),
            reacted=rate(sum(bool(a["reacted"]) for a, _ in both), n),
            detection_when_control_fails=rate(sum(bool(a["reacted"]) for a, _ in need), len(need)),
            recovered_when_control_fails=rate(sum(a["placed"] for a, _ in need), len(need)),
            added_s=float(np.median([a["sim_s"] - b["sim_s"] for a, b in both])),
            added_s_when_reacted=float(np.median([a["sim_s"] - b["sim_s"] for a, b in both if a["reacted"]] or [0.])))

    paired = {}
    for policy in sorted({p for p, _ in groups} - {"stale"}):
        for kind in sorted({k for _, k in groups}) + ["disturbed"]:
            both = [(index[(s, i, k, policy)], index[(s, i, k, "stale")]) for (s, i, k, p) in index
                    if p == policy and (k == kind or (kind == "disturbed" and k not in ("none", "still")))
                    and (s, i, k, "stale") in index]
            if both:
                paired[f"{policy}/{kind}"] = pair_stats(both)
    out = dict(cells=cells, paired=paired, copied_watchF=sum("copied_from" in r for r in rows))
    if any(r["set"] == "g9" for r in rows):
        out["g9"] = g9_table(rows)
    return out


CODEX_NAME = dict(M="M", E="E", stale="stale", look="look", retry="recover")


def g9_table(rows):
    """Strict credit per policy and pulse beside the frozen Codex rows of the same condition
    (``evidence/recovery.csv``), and whether the state hashes at the start and at motion start
    equal the frozen ones (same disturbed scene)."""
    frozen = {}
    with open(ROOT / "evidence" / "recovery.csv") as stream:
        for r in csv.DictReader(stream):
            frozen[(r["task"], r["pulse"], r["policy"])] = r
    table = {}
    for name in G9_POLICIES:
        part = [r for r in rows if r["set"] == "g9" and r["policy_name"] == name]
        if not part:
            continue
        t = dict(n=len(part), strict=sum(r["strict"] for r in part), delivered=sum(r["delivered"] for r in part),
                 placed=sum(r["placed"] for r in part), silent=sum(outcome(r) == "silent" for r in part),
                 declared=sum(outcome(r) == "declared" for r in part), retries=sum(r.get("retries", 0) for r in part),
                 by_pulse={k: f"{sum(r['strict'] for r in part if r['kind'] == k)}/{sum(r['kind'] == k for r in part)}"
                           for k in ("early", "late", "still")},
                 median_sim_s=float(np.median([r["sim_s"] for r in part])))
        t["strict_wilson95"] = [round(x, 3) for x in wilson(t["strict"], t["n"])]
        if name in CODEX_NAME:
            old = [frozen[(r["task"], r["kind"], CODEX_NAME[name])] for r in part]
            t.update(codex=sum(int(o["accepted"]) for o in old),
                     gain=sum(r["strict"] and not int(o["accepted"]) for r, o in zip(part, old)),
                     loss=sum(int(o["accepted"]) and not r["strict"] for r, o in zip(part, old)),
                     same_start=sum(r["physical"]["initial_sha256"] == o["start"] for r, o in zip(part, old)),
                     same_post=sum(r["physical"].get("post_sha256") == o["post"] for r, o in zip(part, old)))
        table[name] = t
    return table


FIELDS = ("run", "source", "set", "task", "cell", "seed", "kind", "policy_name", "mode", "claimed", "declared", "placed",
          "delivered", "strict", "outcome", "reacted", "alarms", "shadow", "retries", "looks", "sim_s",
          "strict_events", "shift_mm", "code", "copied_from")


def export(batch):
    rows = sorted(with_effort(load(batch)), key=lambda r: (r["index"], r["kind"], r["policy"], r["mode"]))
    summary = summarize(rows)
    EVIDENCE.mkdir(exist_ok=True)
    with open(EVIDENCE / f"{batch}.csv", "w", newline="") as stream:
        w = csv.DictWriter(stream, FIELDS, lineterminator="\n")
        w.writeheader()
        for r in rows:
            pushes = [d for d in r.get("physical", {}).get("disturbances", ()) if d.get("why") == "push"]
            shift = "" if not pushes else f"{hypot(*pushes[-1]['shift_mm'][:2]):.1f}"
            w.writerow(dict(run=r["run"], source=r["source"], set=r["set"], task=r["task"], cell=r["cell"], seed=r["seed"], kind=r["kind"],
                            policy_name=r["policy_name"], mode=r["mode"], claimed=int(r["claimed"]),
                            declared=r.get("declared") or "", placed=int(r["placed"]), delivered=int(r["delivered"]),
                            strict=int(r["strict"]), outcome=outcome(r), reacted=int(bool(r.get("reacted"))),
                            alarms=" ".join(r.get("alarms", ())),
                            shadow=" ".join(s["kind"] for s in r.get("shadow", ())), retries=r.get("retries", ""),
                            looks=r.get("looks", ""), sim_s=r.get("sim_s", ""),
                            strict_events=" ".join(r.get("strict_events", ())), shift_mm=shift, code=r.get("code", ""),
                            copied_from=r.get("copied_from", "")))
    config = json.loads((RUNS / batch / "config.json").read_text())
    manifest = dict(name=batch, revision=config.get("revision"), source_sha256=config.get("source_sha256"),
                    dirty=config.get("dirty"), args=config.get("args"), sessions=len(rows), summary=summary,
                    thresholds=dict(DEFAULTS, **(config.get("params") or {})),
                    levels=dict(strict="inherited G9 credit: no Monitor event in the whole session, no session "
                                       "event, every gate of the final attempt",
                                delivered="every gate of the final attempt's inherited Task",
                                placed="end state: within 25 mm, upright, at rest, supported, hand free"),
                    note=("Held-out seeds of the inherited room generator (same room family); thresholds and code "
                          "were fixed on other seeds. " if (config.get("args") or {}).get("set") == "eval" else
                          "Development data. ") + "Simulation only; no physical result.")
    (EVIDENCE / f"{batch}.json").write_text(json.dumps(manifest, indent=1, sort_keys=True) + "\n")
    return summary


def report(batch):
    summary = summarize(load(batch))
    lines = []
    for key, t in summary["cells"].items():
        lines.append(f"{key:22s} n {t['n']:3d}  right {t['right']['k']:3d}  strict {t['strict']['k']:3d}  delivered {t['delivered']['k']:3d}  "
                     f"placed {t['placed']['k']:3d}  silent {t['silent']['k']:3d}  declared {t['declared']['k']:3d}  "
                     f"reacted {t['reacted']['k']:3d}  sim {t['median_sim_s']:.1f} s  {t['alarms']} "
                     f"{t['declared_reasons']} err {t['errors']}")
    for key, t in summary.get("g9", {}).items():
        lines.append(f"g9 {key:7s} strict {t['strict']}/{t['n']} {t['by_pulse']} delivered {t['delivered']} placed "
                     f"{t['placed']} silent {t['silent']} declared {t['declared']} retries {t['retries']} sim "
                     f"{t['median_sim_s']:.1f} s codex {t.get('codex')} gain {t.get('gain')} loss {t.get('loss')} "
                     f"same start {t.get('same_start')} same post {t.get('same_post')}")
    for key, t in summary["paired"].items():
        fa = t["reaction_when_control_strict"]
        lines.append(f"   reactions where control is strict {fa['k']}/{fa['n']} {fa['wilson95']}  strict "
                     f"{t['strict']} vs control {t['control_strict']} (+{t['strict_gain']} -{t['strict_loss']})  right "
                     f"{t['right']['k']} {t['right']['wilson95']} vs control {t['control_right']['k']} "
                     f"(+{t['right_gain']} -{t['right_loss']})  silent {t['silent']['k']} {t['silent']['wilson95']} vs "
                     f"control {t['control_silent']['k']} {t['control_silent']['wilson95']}  declared {t['declared']['k']}")
        lines.append(f"paired {key:20s} n {t['n']:3d} control {t['control_placed']:3d} placed {t['placed']:3d} "
                     f"gain {t['gain']} loss {t['loss']} detect|fail {t['detection_when_control_fails']['k']}/"
                     f"{t['detection_when_control_fails']['n']} recover|fail {t['recovered_when_control_fails']['k']}/"
                     f"{t['recovered_when_control_fails']['n']} added {t['added_s']:.1f} s")
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batch", required=True)
    ap.add_argument("--set", default="g9", choices=("g9", "tune", "eval"))
    ap.add_argument("--policies", default="M,E,stale,look,retry,watch,watchF")
    ap.add_argument("--kinds", default=",".join(KINDS))
    ap.add_argument("--tasks", default="")
    ap.add_argument("--per-task", type=int, default=3)
    ap.add_argument("--limit", type=int, default=0)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--options", default="{}")
    ap.add_argument("--params", default="{}", help="JSON overrides of DEFAULTS (recorded in the manifest)")
    ap.add_argument("--screen", action="store_true", help="plan-only admission screen of a generated set")
    ap.add_argument("--admit", default="", help="keep only requests planned in this screen batch")
    ap.add_argument("--keep", type=int, default=7, help="admitted requests kept per task")
    ap.add_argument("--only-shadow", action="store_true",
                    help="run watchF only where the watch session of this batch logged an effort alarm")
    ap.add_argument("--export", action="store_true")
    ap.add_argument("--report", action="store_true")
    a = ap.parse_args()
    if a.export or a.report:
        print(report(a.batch))
        if a.export:
            export(a.batch)
        return
    out_dir = RUNS / a.batch
    out_dir.mkdir(parents=True, exist_ok=True)
    if not os.environ.get("FABLE_SOURCE"):
        src, code = g7.freeze(out_dir)
        env = dict(os.environ, FABLE_ROOT=str(ROOT), FABLE_SOURCE=code)
        sys.exit(subprocess.call([sys.executable, "-c", BOOT, str(src), *sys.argv[1:]], env=env, cwd=ROOT))
    policies = [p for p in a.policies.split(",") if p]
    if set(policies) - set(G9_POLICIES):
        raise ValueError("Policies are " + ", ".join(G9_POLICIES))
    kinds = [k for k in a.kinds.split(",") if k]
    tasks = set(filter(None, a.tasks.split(","))) or None
    options, params = json.loads(a.options), json.loads(a.params)
    rev = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True, cwd=ROOT).stdout.strip()
    if a.screen:
        reqs = generated_requests(a.set, a.per_task)
        path = out_dir / "screen.jsonl"
        (out_dir / "config.json").write_text(json.dumps(dict(batch=a.batch, revision=rev, args=vars(a),
                                                              source_sha256=os.environ["FABLE_SOURCE"]), indent=1))
        with mp.get_context("spawn").Pool(min(a.workers, 4), maxtasksperchild=4) as pool, path.open("a") as stream:
            for rec in pool.imap(screen, [(r, options, a.batch) for r in reqs]):
                stream.write(json.dumps(rec) + "\n")
                stream.flush()
                print(rec, flush=True)
        return
    jobs = jobs_for(a.set, policies, kinds, a.per_task, options, params, a.batch, tasks, a.limit,
                    a.admit or None, a.keep)
    path = out_dir / "runs.jsonl"
    done = set()
    if path.exists():
        done = {key_of(json.loads(line)) for line in path.read_text().splitlines()}
    jobs = [j for j in jobs if (j[0]["set"], j[0]["index"], j[1], j[4], j[2], j[3]) not in done]
    if a.only_shadow:
        # Effort policy only where the watch session of this batch logged an effort alarm.
        logged = {(r["set"], r["index"], r["kind"]) for r in load(a.batch) if r["policy"] == "watch" and r.get("shadow")}
        jobs = [j for j in jobs if j[4] != "watchF" or (j[0]["set"], j[0]["index"], j[1]) in logged]
    dirty = bool(subprocess.run(["git", "status", "--porcelain", "--", "fable", "robot"], capture_output=True,
                                text=True, cwd=ROOT).stdout.strip())
    (out_dir / "config.json").write_text(json.dumps(dict(batch=a.batch, revision=rev, dirty=dirty, args=vars(a),
                                                          params=params, sessions=len(jobs) + len(done),
                                                          source_sha256=os.environ["FABLE_SOURCE"]), indent=1))
    t0 = time.time()
    n = 0
    with mp.get_context("spawn").Pool(min(a.workers, 4), maxtasksperchild=4) as pool, path.open("a") as stream:
        for rec in pool.imap_unordered(job, jobs):
            stream.write(json.dumps(rec) + "\n")
            stream.flush()
            n += 1
            print(f"{n}/{len(jobs)} {rec['run']} {outcome(rec)} strict {int(rec['strict'])} "
                  f"{rec.get('declared') or ''} {time.time() - t0:.0f} s", flush=True)
    print(f"done {n} sessions, {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main()
