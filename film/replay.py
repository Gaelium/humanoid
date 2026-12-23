"""Repeats one scored run in the commit of its record and saves what the drawing needs. Called by film/shoot.py as a script in its
own process, so that all code it imports (score, rig, control, robot, fable, bodies, plant) is that of the record, not of this tree.

    python -s film/replay.py scored JOB.json      JOB: root (an exported commit), out (a new or an empty folder), run (parameters of score.run:one)
    python -s film/replay.py arm JOB.json         JOB: root (a commit with package 4), out, log (robot-run/1); see film/beside.py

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


def scored(root, out, run):
    import mujoco as mj
    import numpy as np
    from score import run as runner
    seen, make = [], runner.build

    def build(prog, c, options, **kw):
        seen.append(Observer())
        return make(prog, c, options, **dict(kw, observers=(*kw.get("observers", ()), seen[-1])))

    runner.build = build
    try:
        record = runner.one(run)["runs"][0]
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
    body, hand = run.get("body", "outboard155"), run.get("hand", "broad")
    using = getattr(bodies, "using", None)
    with using(body, hand) if using else contextlib.nullcontext():
        request, room = sets.request(run["set"], run["index"]), None
        room = request["room"]
        errors = conditions.Errors(conditions.CONDITIONS[run["conditions"][0]], conditions.hidden(sets.salt(run["set"]), request, "errors"))
        world = errors.world(room)
        case = controllers.brief(request, bodies.settings(body, hand))
        if run["controller"] == "camera":
            case["camera_mount"] = controllers.MOUNT
        _, m, v, _, _ = conditions.builder(errors, room, world)(settings(case, world), stub_plan())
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


def main():
    kind, job = sys.argv[1], json.loads(Path(sys.argv[2]).read_text())
    root, out = job["root"], empty(runpy.run_path(str(Path(__file__).with_name("__init__.py")))["safe"](job["out"]))
    sys.path[0] = root
    os.chdir(root)
    import mujoco as mj
    if mj.__version__ != job["mujoco"]:
        raise SystemExit(f"MuJoCo {mj.__version__}, but the record was made with {job['mujoco']}")
    said = dict(scored=lambda: scored(root, out, job["run"]), arm=lambda: arm(root, out, job["log"]))[kind]()
    (out / "said.json").write_text(json.dumps(said))


if __name__ == "__main__":
    main()
