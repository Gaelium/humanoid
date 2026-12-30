"""Repeats one scored run in the commit of its record and saves what the drawing needs. Called by film/shoot.py as a script in its
own process, so that all code it imports (score, rig, control, robot, fable, bodies, plant) is that of the record, not of this tree.

    python -s film/replay.py scored JOB.json      JOB: root (an exported commit), out (a new or an empty folder), entry and run (score.run:one or bodies.trial:one and its parameters)
    python -s film/replay.py arm JOB.json         JOB: root (a commit with package 4), out, log (robot-run/1); see film/beside.py
    python -s film/replay.py tried JOB.json       JOB: root (the commit of the record), out, clip (an entry of arm/results/clip6.json); see film/mock.py

It looks through one more observer of rig.g7.G7Robot, which reads after the scorer and writes nothing into the simulation. The
caller compares the final state and every other hash with the record. Nothing here reaches a controller: score.run makes and
checks it as in the scored run, and the observer hangs on the robot, which no controller holds.
"""
import json
import os
from pathlib import Path
import runpy
import sys


class Observer:
    """Joint positions at every 5 ms tick, and where the robot touched something it should not. The name is one of those that the scorer refused
    in a controller's reach while both ran in one process: older records are replayed with that scorer."""

    def __init__(self):
        self.robot, self.t, self.q, self.phases, self.touches = None, [], [], [], []

    def __call__(self, robot, t, phase, closed, pairs):
        self.robot = robot
        self.t.append(t)
        self.q.append(robot.v.qpos.copy())
        if not self.phases or self.phases[-1][0] != phase:
            self.phases.append([phase, round(t, 4)])
        mon, allowed, where = robot.mon, robot.task.allowed, robot.v.contact.pos
        for j, (a, b) in enumerate(pairs):              # the test of robot/monitor.py, on the pairs it returns
            if a in mon.robot and not (a in mon.ground and b == mon.floor) and (a, b) not in allowed and (b, a) not in allowed:
                self.touches.append([t, a, b, *where[j]])


def empty(out):
    """The folder to write into, made when it is not there. One that holds anything is refused, so that no replay lands in another take or among
    files that are not its own."""
    if out.is_symlink() or out.exists() and (not out.is_dir() or any(out.iterdir())):
        raise SystemExit(f"{out} is not an empty folder: a replay writes only into a new or an empty one")
    out.mkdir(parents=True, exist_ok=True)
    return out


def scored(root, out, run, entry="score.run:one"):
    import importlib
    import mujoco as mj
    import numpy as np
    from score import run as runner
    seen, make = [], runner.build

    def build(prog, c, options, **kw):
        seen.append(Observer())
        return make(prog, c, options, **dict(kw, observers=(*kw.get("observers", ()), seen[-1])))

    runner.build = build
    try:
        module, name = entry.split(":")
        record = getattr(importlib.import_module(module), name)(run)["runs"][0]          # bodies.trial:one calls score.run:one as well
    finally:
        runner.build = make
    watch = [z for z in seen if z.t]                    # the robot of the leak check never moves
    if record["executed"] and len(watch) == 1:
        z, task = watch[0], watch[0].robot.task
        m, name = z.robot.m, lambda k: mj.mj_id2name(z.robot.m, mj.mjtObj.mjOBJ_GEOM, k)
        about = dict(goal=np.asarray(task.goal).tolist(), start=np.asarray(task.origin).tolist(), furniture=bool(task.furniture),
                     hands=sorted(set(task.first_arm + task.last_arm)), article=sorted(name(k) for k in task.object))
        arrays = dict(t=np.array(z.t), q=np.array(z.q), touches=np.array(z.touches, dtype=float).reshape(-1, 6))
        about["phases"] = z.phases
    elif not record["executed"]:
        m, q, about = still(run, mj)
        arrays = dict(t=np.zeros(1), q=q[None], touches=np.zeros((0, 6)))
    else:
        raise SystemExit("The controller broke: there is nothing to show")
    mj.mj_saveModel(m, str(out / "model.mjb"))
    np.savez_compressed(out / "take.npz", **arrays)
    return dict(record=record, about=about)


def still(run, mj):
    """The room of a run that was refused, with the robot where it stood."""
    import contextlib
    import bodies
    from fable.world import settings, stub_plan
    from robot import home_motion
    from robot.home_layout import FURNITURE
    from score import conditions, controllers, sets
    body, hand, wrist = run.get("body", "outboard155"), run.get("hand", "broad"), (run.get("wrist") or {}).get("mass")
    using = getattr(bodies, "using", None)
    if wrist:
        from robot import package               # only the code of a run that had such a wrist knows how to carry one
    with using(body, hand) if using else contextlib.nullcontext(), package.carried() if wrist else contextlib.nullcontext():
        request, room = sets.request(run["set"], run["index"]), None
        room = request["room"]
        errors = conditions.Errors(conditions.CONDITIONS[run["conditions"][0]], conditions.hidden(sets.salt(run["set"]), request, "errors"))
        world = errors.world(room)
        case = controllers.brief(request, bodies.settings(body, hand))
        if run["controller"] == "camera":
            case["camera_mount"] = controllers.MOUNT
        # The robot that would have run, as score/run.py builds it: with the wrist that it carries, also when its planner was not told how large that is
        _, m, v, _, _ = conditions.builder(errors, room, world)(dict(settings(case, world), **({"wrist_unit": wrist} if wrist else {})), stub_plan())
    goal, _ = home_motion.destination(world)
    goal[0] += world["drive"]
    task, item = request["task"], v.body("article")
    root = m.body("article").id
    article = [mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM, k) for k in range(m.ngeom) if m.body_rootid[m.geom_bodyid[k]] == root]
    return m, v.qpos.copy(), dict(goal=goal.tolist(), start=item.xpos.tolist(), furniture=task in FURNITURE, hands=["a"], article=article, phases=[])


def arm(root, out, log):
    """Package 4's own replay of a trial's commands (arm/replay.py) into its simulated servos, looked at after every bus call."""
    import mujoco as mj
    import numpy as np
    from arm import replay, simbus, trial
    from rig import record
    rows = record.read_stream(log)
    seen, advance, head = [], simbus.SimBus.advance, rows[0]

    def watched(self):
        advance(self)
        if self.t0 is not None and (not seen or self.d.time > seen[-1][1]):
            seen.append((self.t0 + self.d.time, self.d.time, self.d.qpos.copy(), self))

    simbus.SimBus.advance = watched
    try:
        said = replay.replay(rows)
    finally:
        simbus.SimBus.advance = advance
    mj.mj_saveModel(seen[-1][3].m, str(out / "model.mjb"))
    np.savez_compressed(out / "take.npz", t=np.array([z[0] for z in seen]), q=np.array([z[2] for z in seen]), touches=np.zeros((0, 6)))
    goal = trial.place(head["test"], np.array(head["sheet"]))["goal"][:2] if head.get("test") else None
    return dict(replay=said, goal=goal and [float(x) for x in goal])


def touched(jaw, gap=.05):
    """What a finger did to the object: [dict(part, start, end, peak_N, at, down, on)], one for every touch that was never interrupted for longer than gap s. down: the part of the hardest push that
    points to the table, 1 for a finger that presses from above, 0 for one that grips from the side. on: the shape of the object that it met there. jaw: {finger: [(time, N, down, on)]}"""
    out = []
    for part, rows in jaw.items():
        first = 0
        for n in range(1, len(rows) + 1):
            if n == len(rows) or rows[n][0] - rows[n - 1][0] > gap:
                at, peak, down, on = max(rows[first:n], key=lambda x: x[1])
                out.append(dict(part=part, start=rows[first][0], end=rows[n - 1][0], peak_N=float(peak), at=at, down=down, on=on))
                first = n
    return sorted(out, key=lambda z: z["start"])


def tried(root, out, clip):
    """A try of the mock arm in the code of its own commit, by package 4's own functions (arm/replay.py), looked at after every step of the simulation.
    A try on made-up time is done again and writes its log a second time: both have to be the same. A run on the wall clock is played from its log into the
    world that it had. That can't come out the same, so this says how far it is off: the joints from the log, the object from what the mock arm wrote down.
    The log's last line has the time of the last reading before the stop. The bridge cut the torque one cycle later, so the last goal holds until then."""
    import types
    import mujoco as mj
    import numpy as np
    from arm import replay, simbus, trial
    from arm.mockbridge import rows as read
    from rig import record
    log, seen, kept, shim, jaw, force = Path(clip["log"]), [], {}, types.ModuleType("mujoco"), {}, np.zeros(6)
    rows, vars_ = record.read_stream(log), vars(shim)
    head, test, was = rows[0], rows[0]["test"], (simbus.mj, simbus.SimBus.__post_init__, trial.direct, replay.play.run, simbus.SimBus.set_torque)
    vars_.update(vars(mj))
    if not clip["final"]:
        first, events = np.array([r["t"] for r in rows if r["kind"] == "cmd" and r["raw"]]), read(log.with_name("events.jsonl"))
        wrote = np.array([e["t"] for e in events if e["event"] == "write"][1:])         # the first one holds the arm where it is
        start = float((wrote - first).min())                                            # the bridge's clock at the log's zero, late by the time of one message at most
        injected, cut = (next(e["t"] for e in events if what(e)) - start for what in (lambda e: e["event"] == "fault" and e["faults"], lambda e: e["event"] == "torque" and not e["on"]))
        noted = dict(events=[dict(e, t=e["t"] - start) for e in events if e["event"] != "write"], writes_after=sum(e["event"] == "write" and e["t"] - start > cut for e in events))

    def step(m, d):
        mj.mj_step(m, d)
        seen.append((d.time, d.qpos.copy()))
        thing = m.body("object").id
        for i in range(d.ncon if clip["final"] else 0):              # what the jaw does to the object, with its force and how much of that points down
            pair = [int(m.geom_bodyid[g]) for g in d.contact[i].geom]
            if thing in pair and (part := m.body(pair[pair[0] == thing]).name) in ("Fixed_Jaw", "Moving_Jaw"):
                mj.mj_contactForce(m, d, i, force)
                jaw.setdefault(part, []).append((d.time, force[0], float(d.contact[i].frame[2]) * (1. if pair[0] == thing else -1.), m.geom(int(d.contact[i].geom[int(pair[0] != thing)])).name))

    def born(self):
        was[1](self)
        kept["bus"] = self

    def direct(*a, **k):
        kept["arm"], bus = was[2](*a, **k)
        return kept["arm"], bus

    def run(arm, c, stream):
        stream, kept["c"] = trial.ArmStream(out / "log.jsonl", trial.header(arm, "arm.player", test=test, sheet=head["sheet"]), arm), c
        why = was[3](arm, c, stream)
        stream.end(arm.reading.t, outcome=c.outcome, stop=why)
        return why

    def torque(self, enable, ids):
        if not enable and self.on and not clip["final"]:
            self.clock.t = max(self.clock.t, cut)
        was[4](self, enable, ids)
    shim.mj_step, simbus.mj, simbus.SimBus.__post_init__, trial.direct, replay.play.run, simbus.SimBus.set_torque = step, shim, born, direct, run, torque
    try:
        said = replay.again(clip)[0] if clip["final"] else replay.replay(rows, scene=clip["scene"])
    finally:
        simbus.mj, simbus.SimBus.__post_init__, trial.direct, replay.play.run, simbus.SimBus.set_torque = was
    bus, truth = kept["bus"], list(kept["bus"].rows)
    zero = kept["arm"].t0 if clip["final"] else 0.                          # the log counts from there
    # The page as it really lay, from where the object really stood: its goal is the one that counted
    flat, (x, y, yaw) = trial.place(test, np.eye(4)), clip["scene"]["pick"]
    c, s = np.cos(yaw - flat["pick"][2]), np.sin(yaw - flat["pick"][2])
    goal = np.array([x, y]) + np.array([[c, -s], [s, c]]) @ (np.array(flat["goal"][:2]) - flat["pick"][:2])
    t, q = np.array([z[0] for z in seen]) + bus.t0 - zero, np.array([z[1] for z in seen])
    about = dict(goal=[*map(float, goal), clip["scene"]["errors"]["raise_m"]], furniture=False)
    if clip["final"]:
        touches = [(kept["arm"].t0 + a, kept["arm"].t0 + b) for a, b in kept["c"].touches]
        said["worked"], said["numbers"] = trial.judge(test["object"], truth, goal, touches)
        said["log"] = dict(rows=len(rows), same=(out / "log.jsonl").read_bytes() == log.read_bytes())
        about["table"] = [(r["t"] - zero, r["table"], any(a <= r["t"] <= b + .3 for a, b in touches)) for r in truth if r["table"]]
        about["jaw"] = [dict(z, start=z["start"] + bus.t0 - zero, end=z["end"] + bus.t0 - zero, at=z["at"] + bus.t0 - zero) for z in touched(jaw)]
        (out / "log.jsonl").unlink()
    else:
        old = [r for r in read(log.with_name("truth.jsonl")) if t[0] <= r["t"] - start <= t[-1]]
        at = bus.m.jnt_qposadr[bus.m.body("object").jntadr[0]]
        off = [(r["t"] - start, r["on"], 1e3 * float(np.linalg.norm(q[np.searchsorted(t, r["t"] - start), at:at + 3] - r["p"]))) for r in old]
        about["bridge"] = dict(noted, injected=injected, torque_off=cut, looks=len(old), last=off[-1][::2], drop_mm=1e3 * (max(r["p"][2] for r in old if r["on"]) - old[-1]["p"][2]), held_mm=max(x for _, on, x in off if on), fell_mm=max((x for _, on, x in off if not on), default=None))
    mj.mj_saveModel(bus.m, str(out / "model.mjb"))
    np.savez_compressed(out / "take.npz", t=t, q=q)
    return dict(replay=record.clean(said), about=record.clean(about))


def main():
    kind, job = sys.argv[1], json.loads(Path(sys.argv[2]).read_text())
    root, out = job["root"], empty(runpy.run_path(str(Path(__file__).with_name("__init__.py")))["safe"](job["out"]))
    sys.path[0] = root
    os.chdir(root)
    import mujoco as mj
    if mj.__version__ != job["mujoco"]:
        raise SystemExit(f"MuJoCo {mj.__version__}, but the record was made with {job['mujoco']}")
    said = dict(scored=lambda: scored(root, out, job["run"], job.get("entry", "score.run:one")), arm=lambda: arm(root, out, job["log"]), tried=lambda: tried(root, out, job["clip"]))[kind]()
    (out / "said.json").write_text(json.dumps(said))


if __name__ == "__main__":
    main()
