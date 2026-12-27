"""One try: where the object starts and must end, on which arm, what was logged, and whether it worked.

Places are crosses of bimanual-fold's calibration sheet (P1 top left ... P9 bottom right; the arm stands below the
page). The fit measures the sheet in the arm's own readings, so a try needs no other measurement, and a zero error of
the pan joint, which no touch on a loose sheet can show, moves the sheet and the object together.

A try works when a person watching would say so: the object left its support by 20 mm, ends within 20 mm of its cross,
lies still, stands or lies as it began (4 degrees, a spoon 2: 3 mm at one end, a plate's own axis 10), and the jaws are off it. ``judge`` applies that to the simulator's true poses;
at the real arm the owner answers the same three questions. That is ``delivered``. ``strict`` also wants that no part of the
hand touched the table except where the player feels for it, with at most TOUCH_N. Only the simulator can say that. (score.run scores the home robot and has no such bench.)
"""
from functools import lru_cache
import hashlib
import inspect
import subprocess
import time

import numpy as np

from rig import play, record
from . import link, player, robot, simbus
from .bf import frames
from .bf.grid import GRID_LABELS, grid_points_S, recommended_placement
from .bf.servo_log import mapping_from_profile, rad_to_ticks, ticks_to_rad
from .kin import HERE, ArmKinematics, limits
from .mockbridge import MockBridge, rows

OBJECTS = ("block", "spoon", "plate")
NEAR, UP, LEAN, REST = .020, .020, dict(block=4., spoon=2., plate=10.), .4      # m, m, degrees, s that it must have lain still. In its slot the plate
#   comes to rest at up to 8.5 degrees, on one rail or the other; once it has tipped over a rail it lies at 13 or more
ROLLS = True        # may a round plate have turned about its own axis? The owner is asked whether it stands "upright between its rails" (arm.run.SLOT), and nobody sees a round plate's turn. Until 27 December 2026 its lean was taken from two axes
#   that lie in the plate, so one that had rolled on in its slot by a sixteenth of a turn counted as tipped over: 26 of 26 such tries of the study in study_servo/ stood upright, their axis tipped by at most 1.6 degrees. "unturned" in the
#   metrics is the answer by that older rule, and every forecast gives both counts
TOUCH_N = 10.                                                   # package 2's limit for a deliberate touch, per hand
TURNS = {"block": (0, 90), "spoon": (0, 90), "plate": (0,)}     # degrees of the long side from the page's x; plate: its rack
PLAYS = ("rig/api.py", *(f"arm/{n}.py" for n in ("kin", "link", "player", "predict", "robot", "simbus", "trial")),
         *(f"arm/bf/{n}.py" for n in ("frames", "grasp", "grid", "ik", "collision", "servo_log")),
         *(f"arm/models/{n}" for n in ("stock.xml", "stock_jaw.json", "servos.json", "joint-limits.json")))     # what decides a prediction


@lru_cache(maxsize=8)
def kinematics(jaw, own=None):
    return ArmKinematics(jaw, own)


def kin_for(spec):
    """Of this very arm: its joints may be allowed less than the drawing says (arm/kin.py, span), and then the planner turns the wrist the other way round."""
    own = tuple((j.lower, j.upper) for j in spec.arms[robot.TAG])
    return kinematics(spec.name.removeprefix("am-arm200-"), None if own == tuple(map(tuple, limits())) else own)


def nominal_sheet():
    return recommended_placement("left")["T_base_S"]


def place(test, sheet):
    """The test in the arm's base frame, as the player wants it. sheet: 4 x 4 pose of the page."""
    points = dict(zip(GRID_LABELS, frames.apply(sheet, grid_points_S())))
    yaw = frames.yaw_of(sheet[:3, :3]) + np.radians(test["turn"])
    if test["object"] == "plate":
        yaw -= np.pi / 2                                        # the side one eats from looks down the page, at the arm
    at = [(float(points[test[k]][0]), float(points[test[k]][1]), float(yaw)) for k in ("pick", "goal")]
    return dict(object=test["object"], pick=at[0], goal=at[1], size=test.get("size"))


def tests(kind, spec, sheet=None, size=None):
    """-> (tests the planner accepts, reasons for the others)."""
    good, bad = [], {}
    sheet = nominal_sheet() if sheet is None else sheet
    for turn in TURNS[kind]:
        for a in GRID_LABELS:
            for b in (a,) if kind == "plate" else GRID_LABELS:
                if a == b and kind != "plate":
                    continue
                t = dict(object=kind, pick=a, goal=b, turn=turn, size=size)
                try:
                    player.plan(place(t, sheet), spec, kin_for(spec))
                    good.append(t)
                except player.Refusal as e:
                    bad[f"{a}-{b}/{turn}"] = str(e)
    return good, bad


@lru_cache(maxsize=1)
def plays_hash():
    """Of the files that decide what the arm does, as they stood when first asked. A prediction holds for these only."""
    h = hashlib.sha256((inspect.getsource(play.run) + inspect.getsource(play.Player.adjust)).encode())     # all that is used of rig/play.py
    for name in PLAYS:
        h.update(name.encode() + b"\0" + (HERE.parent / name).read_bytes())
    return h.hexdigest()


def commit():
    """HEAD, or the commit whose exported copy a queue job runs in (its folder is named after it)."""
    root = HERE.parent
    if len(root.name) == 40:
        return root.name
    out = subprocess.run(["git", "-C", str(HERE.parent), "rev-parse", "HEAD"], capture_output=True, text=True)
    return out.stdout.strip() or "unknown"


class ArmStream(record.Stream):
    """robot-run/1 with servo ticks. A command is written when its fate is known: raw is null if it was never sent."""

    def __init__(self, path, header, arm):
        super().__init__(path, header)
        self.f.flush()                              # a log that breaks off at once still says whose it is
        self.arm, self.waiting = arm, None
        arm.listener = self                         # what happens while the arm holds still and waits belongs in here too

    def command(self, c, raw=None):
        self.waiting = (c, self.arm.writes)

    def flush(self):
        if self.waiting:
            c, n = self.waiting
            super().command(c, self.arm.sent if self.arm.writes > n else None)
            self.waiting = None

    def reading(self, r, raw=None):
        self.flush()
        super().reading(r, self.arm.raw)

    def event(self, t, name, **detail):
        self.flush()
        super().event(t, name, **detail)

    def end(self, t, **outcome):
        """t: of the last reading. The arm kept its last goal for a moment longer: torque_off is when it let go, null if nobody knows. held_still: since when it had
        waited for a hand."""
        self.flush()
        on = lambda x: None if x is None else round(x - self.arm.t0, 4)
        super().end(t, torque_off=on(self.arm.off_at), asked=on(self.arm.stopped_at), held_still=on(self.arm.held_at), **outcome)


def header(arm, controller, **more):
    return dict(source=arm.spec.source, robot=robot.record_spec(arm), controller=controller, commit=commit(),
                calibrated=arm.spec.notes["calibrated"], bridge=link.BRIDGE, reading=arm.link.bridge.get("reading"), cycle=arm.cycle, loop=arm.loop, **more)


def judge(kind, truth, goal, touches=()):
    """The three questions, answered from the simulator's poses while the arm had torque: without it the arm drops,
    and at the real arm the owner holds it by then. -> (worked, numbers)"""
    truth = [r for r in truth if r["on"]] or truth
    a, z = truth[0], truth[-1]
    start, end = np.array(a["p"]), np.array(z["p"])
    lift = max(r["p"][2] for r in truth) - a["p"][2]
    off = float(np.hypot(*(end[:2] - np.array(goal[:2]))))
    key = "x" if kind == "plate" else "up"                      # a plate stands on its edge: compare both its axes
    lean = min(float(np.dot(a["up"], z["up"])), float(np.dot(a[key], z[key])))
    felt = [any(p <= r["t"] <= q + .3 for p, q in touches) for r in truth]    # deliberate touches, by package 2's rule
    free = z["fixed"] + z["moving"] == 0.
    last = [r for r in truth if r["t"] >= z["t"] - REST]
    crept = max(float(np.linalg.norm(np.array(r["p"]) - end)) for r in last)
    lean = float(np.degrees(np.arccos(np.clip(lean, -1, 1))))
    more = {}
    if kind == "plate":                             # the plate's own axis: how far it has tipped up or down, how far it points another way, and how far the plate has turned about it
        tips, points = (float(np.degrees(f(z) - f(a))) for f in (lambda r: np.arcsin(np.clip(r["up"][2], -1., 1.)), lambda r: np.arctan2(r["x"][1], r["x"][0])))
        more = dict(axis_deg=round(float(np.hypot(tips, (points + 180.) % 360. - 180.)), 1), rolled_deg=round(float(np.degrees(np.arctan2(z["up"][0], z["up"][1]) - np.arctan2(a["up"][0], a["up"][1]))), 1))
    rest = lift >= UP and off <= NEAR and abs(end[2] - start[2]) < .004 and free and crept < .001 and z["t"] - a["t"] > REST
    worked, stands = rest and lean <= LEAN[kind], rest and more.get("axis_deg", lean) <= LEAN[kind]
    return bool(stands if ROLLS else worked), dict(more, stands=bool(stands), unturned=bool(worked), lift_mm=round(1000 * lift, 1), off_mm=round(1000 * off, 1), lean_deg=round(lean, 1), higher_mm=round(1e3 * float(end[2] - start[2]), 1), crept_mm=round(1e3 * crept, 2),
                              hand_off=bool(free), table_N=max(r["table"] for r, f in zip(truth, felt) if not f), touch_N=max((r["table"] for r, f in zip(truth, felt) if f), default=0.))


def scene(test, condition, seed, sheet, arm=None):
    """The true world of one try. Only the servo bus and the scorer get it."""
    at = place(test, sheet)
    return dict(object=at["object"], size=at["size"], pick=at["pick"], errors=simbus.errors(condition, seed, arm), seed=seed), at


def bus_spec(config, scene, q0):
    """scene may hold "servos", the profile that puts the simulated servos' scales where they really are when the config's profile is only what a
    calibration found. The arm then starts where the config reads q0."""
    start, servos = [*map(float, q0), kinematics(config.jaw).jaw.to_joint(.040)], scene.get("servos", config.profile)
    if servos is not config.profile:
        start = [float(ticks_to_rad(rad_to_ticks(x, a), b)) for x, a, b in zip(start, mapping_from_profile(config.profile), mapping_from_profile(servos))]
    return dict(jaw=config.jaw, scene=scene, profile=servos, start=start, hand="start")        # somebody holds it until torque comes on


def direct(config, scene, q0, limits=robot.Limits()):
    """A mock arm in this process on made-up time: about 30 times faster than real time, and repeatable."""
    clock = link.Clock()
    bus = simbus.bus_from(bus_spec(config, scene, q0), clock=clock)
    cost = dict(read_state=scene["errors"].get("read", .018), write_targets=.003)       # s per request; bimanual-fold logs: 11 to 45 ms per read
    wire = link.Link("", "", transport=link.Direct(bus, clock, lambda op: cost.get(op, .002)), clock=clock)
    return robot.ArmRobot(config, wire, kin_for(robot.spec_for(config)), limits, clock=clock, sleep=clock.sleep, tell=lambda s: None), bus


def mock(config, scene, q0, folder, limits=robot.Limits(), tell=lambda s: None):
    """A mock arm behind the real bridge code in its own process. -> (robot, MockBridge)"""
    b = MockBridge(folder, bus_spec(config, scene, q0))
    try:
        return robot.ArmRobot(config, link.Link(b.url, b.token), kin_for(robot.spec_for(config)), limits, tell=tell), b
    except Exception:
        b.stop()
        raise


def end_state(bus):
    return hashlib.sha256(bus.d.qpos.tobytes() + bus.d.qvel.tobytes()).hexdigest()


def cause_of(why, outcome, phase, worked):
    if worked:
        return "none"
    if outcome == "missed":
        return "gripping"
    if outcome == "dropped":
        return "carrying"
    return dict(approach="reaching", reach="reaching", close="gripping", lift="carrying", carry="carrying", lower="carrying").get(
        phase, "releasing") if why != "done" else "releasing"


def run(test, config, condition, seed, sheet=None, arm=None, name="arm-first", index=0, stream=None, folder=None, wrap=None, true_sheet=None, options=None, head=None, servos=None):
    """One try on a mock arm -> run/1 record. sheet: where the arm believes the page is; true_sheet: where it is. servos: see bus_spec. folder: use the real bridge process and wall-clock time.
    wrap(controller, robot, bridge) -> controller with after(robot, bridge), for fault injection."""
    sheet = nominal_sheet() if sheet is None else np.asarray(sheet)
    believed = place(test, sheet)
    true, _ = scene(test, condition, seed, sheet if true_sheet is None else true_sheet, arm)
    if servos:
        true["servos"] = servos
    kin, t0 = kin_for(robot.spec_for(config)), time.time()
    rec = dict(format=record.RUN, source="mock", request=dict(set=name, index=index, task=test["object"], cell="sheet", familiar=True, test=test, seed=seed, arm=arm),
               controller="arm.player", options=options or {}, body="am-arm200", hand=config.jaw, stepper="python",
               condition=dict(dict(name="none", pos_mm=0., low_mm=0., zero_mrad=0., play_mrad=0., mu_scale=1.), **condition),
               executed=True, delivered=False, strict=False, cause="refusing", refusal=None, events=[], event_s={}, metrics={},
               hashes=dict(code=plays_hash()), plan_s=0., sim_s=0., duration_s=0.)
    try:
        c = player.make(believed, robot.spec_for(config), {robot.TAG: kin}, **(options or {}))
    except player.Refusal as e:
        return record.check(record.clean(dict(rec, executed=False, refusal=e.why, plan_s=time.time() - t0)))
    rec["plan_s"], t1 = time.time() - t0, time.time()
    q0, b = c.segs[0].path[0], None
    a, bus = direct(config, true, q0) if folder is None else mock(config, true, q0, folder)
    b = None if folder is None else bus
    a.trims = not c.level
    log = stream and ArmStream(stream, header(a, "arm.player", test=test, sheet=sheet, **(head or {})), a)
    try:
        outer = wrap(c, a, b) if wrap else c
        why = play.run(a, outer, log)
        if wrap:
            outer.after(a, b)
        if folder is None:
            truth = list(bus.rows)
        else:
            truth = rows(b.truth)
    finally:
        a.close()
        if b:
            b.stop()
    phase = c.segs[min(c.k, len(c.segs) - 1)].phase
    worked, numbers = judge(test["object"], truth, place(test, sheet if true_sheet is None else true_sheet)["goal"],
                            [(a.t0 + p, a.t0 + q) for p, q in c.touches])
    worked = worked and why == "done" and c.outcome == "finished"
    if folder is None:                              # the same try run again must end in the same state, or its film is not of this try
        rec["hashes"]["final"] = end_state(bus)
    events = [] if why == "done" else [why]
    if why == "done" and c.outcome != "finished":
        events = [c.outcome.split(":")[0]]
    rec.update(delivered=worked, strict=worked and not events and numbers["table_N"] == 0. and numbers["touch_N"] <= TOUCH_N, cause=cause_of(why, c.outcome, phase, worked), events=events, sim_s=time.time() - t1, duration_s=a.reading.t,
               metrics=dict(numbers, stop=why, detail=a.why[1], torque_cut=a.why[2], held_still=a.held_at is not None, cycle_ms=a.beat_ms(), outcome=c.outcome, phase=phase, felt_mm=None if c.felt is None else round(1e3 * c.felt, 2)))
    if log:
        log.end(a.reading.t, outcome=c.outcome, stop=why)
    return record.check(record.clean(rec))
