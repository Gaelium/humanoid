"""One request, one plan, one run per condition. The entry for simq is ``score.run:one``.

A planner or a controller that raises gives failed records (event "error", metrics.broke says where). Only a leak, a wrong
parameter or a broken harness fails the job, and score/table.py counts that as a failure in every condition asked for.

What the leak checks cover
    Planner and controller run in a closed process (score/closed.py), one fork per plan and per run. They get their arguments and
    can import the project's code. An audit hook refuses the rest by default: files, folders, programs, sockets. The kernel (Landlock)
    shuts the files besides. A try fails the job, caught or not. That stops accidents, not an author who wants to get round it: what
    exactly holds and what does not stands in score/closed.py.
    What is handed over is searched before every run (score/leaks.py): for values that are hidden, for facts that are the same in
    all conditions (unscaled zeros, direction of the offset, numbers near a seed, the salt turned or shifted), and by comparing it
    bit for bit with what is handed over in a world with other errors.
    What cameras hand over is searched too. For the planner (leaks.camera, leaks.borrowed): the calibration must be the nominal one with nothing
    tied to it, and no exact number of the true room may stand in the room that the planner worked out. For the controller, every frame of a camera on
    the hand before it is delivered (score/looks.py): fields, time, uncertainty, hidden numbers, places or pixels too good to be true.
    With the option sight or the planner switch nearer every frame of the robot's own fixed camera is made a second time from the hidden draws and compared pixel by pixel, for planner and controller, and so is
    everything that a reading brings (score/looks.py, planned and Fixed). It costs about .1 s for a frame.
    After the last run a second controller gets the recorded readings and must send the same bits, or something else than the
    readings decided: the clock, a random draw, an address in memory.
What they cannot cover
    Knowledge written into the code or its constants. Somebody who worked out the errors of dev150 elsewhere can commit them as a
    table, looked up by the room. Only reading the code, and requests that nobody has seen, help against that. So the job of the
    final set asks for another salt.
    Small whole numbers, the request index for example: the search cannot tell them from others. The closed process keeps them out.
    A hidden value that was rounded, is the same in all conditions and came in through the arguments of this file.
    Time, inside a run: a controller can measure how long the simulator takes for a step. The second controller then disagrees,
    unless the first only watched.
    Code that goes round the hook by ctypes or switches it off, which plain Python can. The kernel still shuts the files.
    A planner that another entry puts in the place of controllers.known or controllers._plan runs in this process, under the hook but
    beside the scorer's memory, where it can read what is hidden. metrics.closed then says "guarded here", the table prints that beside
    the row and score.table compare refuses it. Name it in controllers.WHERE instead, and it runs in the closed process.
    ``legacy`` runs, which have none of this.

    python -m score.run jobs --set dev150 --controllers known,camera --conditions none,firstbuild --first 15 > jobs.jsonl
    python -m simq submit --batch pkg2-base01 --track pkg2 --entry score.run:one --jobs jobs.jsonl
    python -m score.table pkg2-base01

Parameters: set, index, controller (known, camera), conditions (names of score.conditions), and if wanted options
(switches of control.make), planner (switches of the planning step), body, hand, claim (final set only), stepper (c, or
python for the reference; the record says which one ran).
``study`` true: this run is a study and no score. Its record says so and score.table never counts it in a headline. The options retry, look and eye
are refused without it, and score/verdict.py says why.
``legacy`` reproduces rows of error_test_runs.csv: hidden seeds equal to the request seed, only the article offset
sideways (``offset`` "scene" shifts everything), and the old feedback player with raw forces. Never use it for a score.
``contacts`` "all" keeps every forbidden contact in metrics.grazes, for python -m score.grazes, and the article's way at every tick in metrics.track (score/way.py);
metrics.hits and metrics.way are there without it.
metrics.press says how hard the article was pressed on what supports it (score/press.py). A verdict asks for it only with brush and scrubber (verdict.bore).
metrics.press.scale is a second figure beside that: what scales under each support would have shown over 10 ms (score/press.py). In every record since 30 December 2026, ``scale`` false leaves it out. Every other field stays
as it is, and no verdict asks for it.
metrics.step_max_ms is the longest time that the controller took for one command, step_max_at which command that was, steps_s the time for all commands together, and
make_s that of its constructor. It is the wall time of this computer, with the way to the closed process and back. The simulated robot doesn't wait for it, and no verdict asks for it.
``wrist`` {"mass": NAME, "plan": true, "cell": NAME}, all optional: the simulated robot carries a wrist that weighs something (robot.package.UNITS) and feels with a sensor that errs (rig.g7.CELLS).
Off by default. With ``plan``, which needs ``mass``, the planner knows how large that wrist is: it plans and checks clearances with its boxes (wrist_case, bodies.settings). Without it, it plans for a hand without them.
Neither planner nor controller is told anything else but the noise and the step of the sensor; the drives balance the design mass. A camera sees the wrist that the robot carries, whatever the planner knows.
All of it stands among the options of the record, so that no table takes such a run for one of the ordinary robot.
``gloss`` from 0 to below 1, for the option sight only: hands of a black or glossy surface. This share of the points on them is missing in the frames that the robot takes while it runs (plant/frames.py). Off by default. It
stands among the options of the record. The other thing that sight takes for granted, the shape of the hand, is a setting of its own: "sight": {"bulk": 0.002} lays a model over the picture whose hand is 2 mm larger
on every side than the one that the robot has (control/sight.py). The robot itself is never changed.
metrics.sight says what each of those frames should have found, from the simulator. The controller gets nothing of it. metrics.frames says how many frames were compared before the plan (planned) and in the run (exposed: when,
given: how many reached the controller), and charged_s for how long the robot stands still for the computing of one look. metrics.looks_s has beside it how long this computer took for each: the step in which the controller got the frame,
with the way there and back. plan_check_s and check_s: what the comparison itself took.
``loads`` true keeps metrics.loads: what every joint drive gave at most and on average against its limits, as read at each tick of 5 ms, and how long wrist drives were at their limits.
``start`` "plan" puts the true joints at the planned start instead of where the encoders read it (rig.g7, ``held``), as in
all batches before 23 December; legacy runs do so by themselves.
"""
import argparse
import contextlib
import copy
import functools
import json
import time
import traceback

import numpy as np

import bodies
import control
try:
    import plant
except ModuleNotFoundError as error:
    if error.name != "plant":
        raise
    plant = control
from rig import g7 as sim, legacy as old, planner, play, record    # planner: before any body or hand is installed, for ``_here``

from robot import package
from simq import parts

from . import closed, conditions, controllers, inside, leaks, looks, sets, verdict
from .grazes import Grazes
from .observe import Observer
from .press import NOTHING
from .way import NOTHING as UNMOVED, Way

KEEP = ("dock_mm dock_deg prior_mm acquired_ms carry_fraction first_loss drift_mm overlap_ms clear_s rise_mm open_result "
        "stroke_mm peak_scrub_N end_mm heading_deg tilt_deg peak_tilt_deg free retreat_mm speed_m_s supported_s reach_min_mm "
        "duty_ratio wrist_Nm wrist_N tip_mm wheel_slip_mm interference saturated_fraction delay_ms frames_lost deepest attempts "
        "extra_s extra allowed tool_N").split()       # extra and allowed: seconds beyond the program by option, and the most each option may use


def sha(x):
    from robot.ledger import canonical, digest
    return digest(canonical(record.clean(x)).encode())


def build(prog, c, options, **kw):
    """The simulated robot. Package 3 may supply one that gives a closed-loop controller more time: robot(prog, options, **kw) in
    its package plant, or in control while that is not there. It must pass every keyword on to rig.g7.G7Robot."""
    maker = getattr(plant, "robot", None)
    if maker is None:
        return sim.G7Robot(c, prog, **kw)
    scored = copy.deepcopy(prog)
    scored.c = c
    return maker(scored, options, **kw)


def scored(p):
    """Raises unless the job is a run that may be scored, or says that it is a study."""
    if p.get("study", False) not in (True, False):
        raise ValueError("study is true or false")
    if p.get("planner", {}).get("lower") and p["planner"].get("nearer"):
        raise ValueError("lower and nearer don't go together: the robot would drive in with its arm down, and nobody has looked at that")
    if p.get("gloss") and not (p.get("options", {}).get("sight") and 0. < p["gloss"] < 1.):
        raise ValueError("gloss is a share of points from 0 to below 1, and only the option sight looks at the hands")
    if some := controllers.parted(p.get("planner", {})):
        raise ValueError(f"The switches of seeing and force hold for every task or for none: {', '.join(some)}. Only the others may say tasks, skip or more")
    mine = [k for k in verdict.STUDY if p.get("options", {}).get(k)] + ["nearer"] * bool(p.get("planner", {}).get("nearer"))
    if mine and not p.get("study"):
        raise ValueError(f"No scored run has the option {', '.join(mine)}: see STUDY RUNS in score/verdict.py. A job that says \"study\": true may, and is in no headline")


def one(p):
    """Returns {"runs": [...]}, one checked run/1 record per condition."""
    scored(p)
    using = getattr(bodies, "using", None)      # package 6: another body needs its own arm solver and model builder
    body, hand = p.get("body", "outboard155"), p.get("hand", "broad")
    camera = ("scipy.ndimage", "scipy.optimize", "scipy.spatial.transform") * (p["controller"] == "camera")
    with (using(body) if using else contextlib.nullcontext()), _wrist(p.get("wrist", {})), closed.Closed(body, hand, ("mujoco", *camera)) as box:
        return _one(p, box)


def _wrist(w):
    if set(w) - {"mass", "plan", "cell"} or w.get("plan", False) not in (True, False):
        raise ValueError(f"wrist takes mass, plan (true or false) and cell: {w}")
    if w.get("plan") and not w.get("mass"):
        raise ValueError("The planner can know the size of a wrist only if the robot carries one: plan needs mass")
    return package.carried() if w.get("mass") else contextlib.nullcontext()


_COMMITTED = {k: getattr(controllers, k) for k in ("known", "camera", "_plan")}


def _planner(name, box, back):
    """-> (function that plans, how it is closed)."""
    if name in controllers.WHERE or not back and all(getattr(controllers, k) is f for k, f in _COMMITTED.items()):
        return (lambda *given, **options: box.plan(controllers.WHERE.get(name, f"controllers:{name}"), given, options)), "closed process"
    f = getattr(controllers, name)

    def _here(*given, **options):
        t = time.perf_counter()
        with contextlib.nullcontext() if back else closed.guarded():
            plan = f(*given, **options)
        return plan.prog, plan.refusal, plan.believed, plan.info, time.perf_counter() - t
    return _here, "open" if back else controllers.HERE


def _one(p, box):
    sets.admit(p)
    request = sets.request(p["set"], p["index"], p.get("claim"))
    salt, back = sets.salt(p["set"], p.get("claim")), bool(p.get("legacy"))

    def hidden(stream):
        return request["seed"] if back else conditions.hidden(salt, request, stream)
    body, hand, name = p.get("body", "outboard155"), p.get("hand", "broad"), p["controller"]
    wrist = p.get("wrist", {})
    case = controllers.brief(request, bodies.settings(body, hand, wrist.get("mass") if wrist.get("plan") else None), request["seed"] if back else 0)
    room, image, framed = request["room"], None, {}
    if name not in controllers.NAMES:
        raise ValueError(f"Unknown controller {name}")
    if name == "camera":
        case["camera_mount"] = controllers.MOUNT
        there = dict(case, wrist_case=wrist["mass"]) if wrist.get("mass") else case            # the robot in the picture is the one that carries it
        more = {k: True for k in ("second", "lower", "nearer") if control.chosen(p.get("planner", {}).get(k), case["task"])}
        frames = controllers.picture(there, room, hidden("camera"), **more)
        if "nearer" in more or control.chosen(p.get("options", {}).get("sight"), case["task"]):         # a further frame of the fixed camera: all of them are made again
            t = time.perf_counter()
            framed = dict(frames=dict(planned=looks.planned(there, room, hidden("camera"), frames, **more)), plan_check_s=round(time.perf_counter() - t, 2))
        image = frames[1]
        from robot import home_view
        leaks.camera(frames[0], home_view.calibration(controllers.MOUNT), image)
        if "second" in more:
            from control import see
            leaks.camera(frames[2], see.second(), frames[3])
        if "nearer" in more:
            from control import nearer
            leaks.camera(frames[-2], nearer.moved(frames[0], nearer.way(case["task"], *frames[:2])), frames[-1])
    broken, plan_s = {}, 0.
    planner_, how = _planner(name, box, back)
    try:
        *plan, plan_s = planner_(case, *([x.copy() if isinstance(x, np.ndarray) else x for x in frames] if name == "camera" else (controllers.anonymous(copy.deepcopy(room)),)), **p.get("planner", {}))
        plan = controllers.Plan(*plan)
    except leaks.Leak:
        raise
    except Exception as error:                  # a planner that breaks has not delivered anything: a failure in every condition
        text = str(error) if isinstance(error, closed.Broken) else traceback.format_exc()
        plan, broken = controllers.Plan(refusal="other"), dict(broke="planner", error=text[-1500:])
    base = dict(format=record.RUN, source="sim", controller=name, body=body, hand=hand, stepper=p.get("stepper", "c"),
                options=dict(p.get("options", {}), **{k: p[k] for k in ("planner", "wrist", "gloss") if p.get(k)}),
                request={k: request[k] for k in (*record.IDENTITY, "seed")}, refusal=plan.refusal, executed=plan.prog is not None,
                plan_s=round(plan_s, 3), sim_s=0., duration_s=0., events=["error"] * bool(broken),
                event_s=dict(error=0.) if broken else {})
    base["request"].update(salt=sha(salt)[:12], legacy=back, claim=p.get("claim"), start=p.get("start", "plan" if back else "held"),
                           offset=p.get("offset", "article" if back else "scene"), **({"study": True} if p.get("study") else {}))
    hashes = dict(believed_room=sha(plan.believed) if plan.believed else None, room=sha(room))
    metrics = dict(plan.info, closed=how, **broken, **framed)
    if image is not None:
        from robot.home_percept import pose_score
        from robot.ledger import digest
        hashes["image"] = digest(image.astype("<u2").tobytes())
        hashes.update({f"image{n}": digest(x.astype("<u2").tobytes()) for n, x in enumerate(frames[3::2], 2)})      # of second, of nearer, or of both in this order
        if plan.believed and not back:
            leaks.borrowed([plan.believed, plan.prog.notes if plan.prog is not None else None], room)
        if plan.believed:                       # scoring only, after the program is fixed
            metrics["pose"] = pose_score(room, plan.believed)
            metrics["unseen"] = [n for n in ("upper_unit",) if n in conditions.fixtures(room) and n not in conditions.fixtures(plan.believed)]
    if plan.prog is not None:
        metrics.update(screen_mm=1000. * plan.prog.screen, notes=plan.prog.notes)
        hashes["path"] = sha(plan.prog.recipe())
        base["duration_s"] = float(plan.prog.duration)
    runs, played, decoy = {}, [], None
    if plan.prog is not None and not back:
        other = lambda stream: conditions.hidden("decoy", request, stream)
        decoy = Built(plan, room, conditions.Errors(conditions.DECOY, other("errors")), other, p)
        decoy.trace
    # Every run has a controller in a new process, so it can't remember the last one. Nor may the order say which condition it is in.
    for n in np.random.default_rng([hidden("order"), 5]).permutation(p["conditions"]).tolist():
        errors = conditions.Errors(conditions.CONDITIONS[n], hidden("errors"))
        r = dict(copy.deepcopy(base), condition=errors.condition.record(), metrics=copy.deepcopy(metrics), hashes=dict(hashes))
        if plan.prog is not None:
            _execute(r, plan, room, errors, hidden, salt, p, decoy, box, played)
        r["metrics"]["order"] = len(runs)
        runs[n] = record.check(record.clean(verdict.judge(record.clean(r))))
        parts.keep(runs[n])
    t = time.perf_counter()
    box.check(played)
    return dict(runs=[runs[n] for n in p["conditions"]],
                replay=dict(runs=len(played), commands=sum(len(x.commands) for x in played), s=round(time.perf_counter() - t, 2), landlock=box.kernel))


class Built:
    """The simulated robot of one run and what a controller for it gets. ``hidden``: the seed of each hidden stream."""

    def __init__(self, plan, room, errors, hidden, p):
        self.back = back = bool(p.get("legacy"))
        self.prog = prog = copy.deepcopy(plan.prog)
        start = prog.c["room"] if back else room    # the old test shifted the planner's copy, rounded to 0.1 um
        self.world, self.watch, self.grazes, self.way = errors.world(start), Observer(), Grazes(bool(p.get("scale", True))), Way()
        self.errors = errors
        whole = p.get("offset", "article" if back else "scene") == "scene"
        if not whole and p.get("offset", "article") != "article":
            raise ValueError("offset is scene or article")
        wrist = p.get("wrist", {})
        sees = control.chosen(p.get("options", {}).get("sight"), prog) and not back      # the controller takes further frames of the robot's own camera (plant/frames.py)
        if sees and not whole:
            raise ValueError("The further frame of sight goes with the whole scene moved, offset scene")
        self.robot = build(prog, dict(prog.c, mode="A", seed=hidden("robot"), **({"wrist_unit": wrist["mass"]} if wrist.get("mass") else {})), p.get("options", {}), world=self.world,
                           zero=errors.zero if errors.condition.zero_mrad else None, play=errors.play, seed=hidden("readings"),
                           stepper=sim.STEPPERS[p.get("stepper", "c")], observers=(self.watch, self.grazes, self.way),
                           held=dict(held=True, plan=False)[p.get("start", "plan" if back else "held")],
                           build=conditions.builder(errors if whole else conditions.Errors(conditions.CONDITIONS["none"], 0), start, self.world),
                           **({"sensors": sim.CELLS[wrist["cell"]]} if wrist.get("cell") else {}),
                           **({"own": dict(seed=hidden("camera"), shift=errors.shift, turned=errors.condition.turned, lost=p.get("gloss", 0.))} if sees else {}))
        if back:
            self.player = old.LegacyPlayer(prog, self.robot.spec, self.robot.kin)
            self.player.robot = self.robot
            return
        spec, kin = sim.handed(self.robot)
        self.given, self.options = dict(program=prog, spec=spec, kin=kin), p.get("options", {})

    @functools.cached_property
    def trace(self):
        return leaks.Trace(self.given)

    def sealed(self):
        return inside.pack(tuple(self.given.values()))


def _execute(r, plan, room, errors, hidden, salt, p, decoy, box, played):
    t = time.perf_counter()
    z = Built(plan, room, errors, hidden, p)
    robot, watch = z.robot, z.watch
    r["hashes"]["true_room"] = sha(z.world)
    if z.back:
        player = z.player
    else:
        secret = leaks.secrets(errors, [hidden(s) for s in ("errors", "robot", "readings", "camera")], salt, room, z.world,
                               plan.believed if r["controller"] == "camera" else None, r["request"])
        leaks.check(z.trace, secret)
        leaks.same(z.trace, decoy.trace)
        if getattr(robot, "own", None):
            looks.scene(robot.m, robot.v, (decoy.robot.m, decoy.robot.v), errors, decoy.errors)
        try:
            player = box.controller(errors.condition.name, z.sealed(), z.options)
        except closed.Broken as error:
            r.update(events=["error"], event_s=dict(error=0.))
            r["metrics"].update(broke="controller", error=str(error), end_s=0., hits=[], hit_count=0, press=NOTHING, way=UNMOVED)
            return
        played.append(player)
        if getattr(robot, "camera", None):          # every frame of the camera on the hand is searched before the controller gets it
            player = looks.Watch(player, robot, secret)
        if getattr(robot, "own", None):             # and of the fixed camera every frame is made again and compared
            player = looks.Fixed(player, robot, hidden("camera"), errors, p.get("gloss", 0.), pause(p, z.prog), r["metrics"].get("frames"))
    try:
        r["metrics"]["ended"] = play.run(robot, player)
        row = robot.score() if robot.i else dict(events=[], event_s={}, metrics={}, end_s=0.)
    except leaks.Leak:
        raise
    except Exception:                           # the harness broke: counted, never hidden
        row = dict(events=["error"], event_s={"error": robot.i * robot.dt}, metrics={}, end_s=robot.i * robot.dt)
        r["metrics"].update(broke="run", error=traceback.format_exc()[-1500:])
    if not z.back:
        player.finish()
        r["metrics"].update(step_max_ms=round(1e3 * player.longest[0], 1), step_max_at=player.longest[1])      # wall time of this computer, with the way there and back
        r["metrics"].update(steps_s=round(player.spent, 3), make_s=round(player.making, 3))        # the same for all steps together, and for the start of the controller
        if player.how == "S":                   # a stop with a reason, whatever it is worth: the robot itself did not stop
            r["metrics"].update(ended="controller", stopped=player.why)
        if player.how in ("X", "D") or not robot.i and "error" not in row["events"]:
            row.update(events=[*row["events"], "error"], event_s=dict(row["event_s"], error=row["end_s"]))
            r["metrics"].update(ended="controller", broke="controller", error=player.why or "it ended the run before the first command")
    m = row["metrics"]
    r.update(events=list(row["events"]), event_s=dict(row["event_s"]), sim_s=round(time.perf_counter() - t, 2))
    r["metrics"].update({k: m[k] for k in KEEP if k in m}, end_s=row["end_s"], early=row.get("early"))
    if m.get("support_audit"):
        r["metrics"].update(peak_N=m["support_audit"]["peak_N"])
    r["metrics"].update(dict(z.grazes.found(), **z.grazes.press.found(z.grazes.unread()), way=z.way.report(), observed=watch.report(z.grazes.spans())) if watch.robot is not None else dict(hits=[], hit_count=0, press=NOTHING, way=UNMOVED))
    if watch.robot is not None:
        r["metrics"]["accident"] = z.grazes.at(r["metrics"]["observed"]["accident_s"])
    if p.get("contacts") == "all" and watch.robot is not None:
        r["metrics"].update(grazes=z.grazes.report(), track=z.way.track())
    if p.get("loads") and robot.i:
        r["metrics"]["loads"] = loads(robot, m)
    if getattr(robot, "own", None):
        r["metrics"]["sight"] = robot.own.looked
        r["metrics"].update(player.report())
    if isinstance(getattr(player, "log", None), dict):
        r["metrics"]["controller"] = player.log         # what its parts say they did, and which were switched on
    r["stepper"] = robot.stepper.name
    r["hashes"].update(assets=robot.assets, initial=robot.metrics["initial_sha256"], final=m.get("final_sha256"))


def pause(p, prog):
    """s that the robot stands still for the computing of one look of sight."""
    from control import sight
    mine = control.chosen(p["options"]["sight"], prog)
    return (mine if isinstance(mine, dict) else {}).get("think", sight.Settings.think)


def loads(robot, m):
    """N m, and N for the lifts, of both arms, six joints each. peak and rms: as read at each tick. applied, asked, clipped_ms: of the wrist drives, at every step of .25 ms."""
    s = robot.servo
    out = dict(peak=s.peak, rms=np.sqrt(s.rms / max(s.samples, 1)), limit=s.limit, continuous=np.tile(s.d.continuous, 2))
    out = {k: [round(float(x), 4) for x in v] for k, v in out.items()}
    axes = (m.get("wrist_audit") or {}).get("axes", {})
    pwm = (m.get("wrist_pwm") or {}).get("axes", {})
    return dict(out, wrist={k: dict(limit=round(a["limit_Nm"], 4), asked=round(float(a["requested_Nm"]), 4), applied=round(float(a["applied_Nm"]), 4), clipped_ms=round(float(a["clipped_ms"]), 2),
                                    at_s=round(float(a["peak_s"]), 3), phase=a["peak_phase"], pwm=round(float(pwm[k]["peak_command"]), 4) if k in pwm else None,
                                    pwm_ms=round(float(pwm[k]["clipped_ms"]), 2) if k in pwm else None, rms_A=round(float(pwm[k]["rms_A"]), 4) if k in pwm else None,
                                    peak_A=round(float(pwm[k]["peak_A"]), 4) if k in pwm else None) for k, a in axes.items()})


def neutral(p):
    """One run three ways: Python without the observer, Python with it, compiled with it. The final states must be equal
    bit for bit, and both observers must have seen the same."""
    request = sets.request(p["set"], p["index"])
    plan = controllers.known(controllers.brief(request, {}), request["room"])
    errors = conditions.Errors(conditions.CONDITIONS[p["condition"]], 1)
    world, final, names, seen = errors.world(request["room"]), [], [], []
    for name, watch in (("python", ()), ("python", (Observer(),)), ("c", (Observer(),))):
        robot = sim.G7Robot(dict(plan.prog.c, mode="A", seed=2), plan.prog, world=world, zero=errors.zero, play=errors.play,
                            seed=3, stepper=sim.STEPPERS[name], observers=watch, build=conditions.builder(errors, request["room"], world))
        play.run(robot, control.make(plan.prog, robot.spec, robot.kin))
        final.append(robot.score()["metrics"]["final_sha256"])
        names.append(robot.stepper.name)
        seen += [record.clean(w.report()) for w in watch]
    return dict(p, task=request["task"], final=final, steppers=names, observed=seen[0], same=len(set(final)) == 1 and seen[0] == seen[1])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("do", choices=("jobs",))
    ap.add_argument("--set", default=sets.DEV)
    ap.add_argument("--controllers", default="known,camera")
    ap.add_argument("--conditions", default=",".join(conditions.MAIN))
    ap.add_argument("--first", type=int, default=150, help="dev150 is ordered so that any multiple of 15 is balanced by task")
    ap.add_argument("--skip", type=int, default=0)
    ap.add_argument("--more", default="{}", help="further parameters of every job, as JSON")
    a = ap.parse_args()
    for i in range(a.skip, a.first):
        for name in a.controllers.split(","):
            print(json.dumps(dict(json.loads(a.more), set=a.set, index=i, controller=name, conditions=a.conditions.split(","))))


if __name__ == "__main__":
    main()
