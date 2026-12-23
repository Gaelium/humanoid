"""Does another simulator reach the verdicts of CPU MuJoCo 3.3.7? Plays the reference's own programs on it.

    python -m rig.versus jobs [--conditions base,mid] > jobs.jsonl         one job per request of the error test
    python -m simq submit --batch B --track pkg1 --entry rig.versus:cpu --jobs jobs.jsonl             MuJoCo 4.1.0, CPU
    python -m simq submit --gpu --batch B --track pkg1 --entry rig.versus:warp --jobs jobs.jsonl      MuJoCo Warp, GPU
    python -m simq compare score/error_test_runs.csv B --need 98 [--verdict end_state_right]

Planning always runs on 3.3.7, in its own process, so both sides get the same program, room and injected errors; the hash
of the model text is checked. The other side runs under the interpreter of the GPU lane, which has MuJoCo 4.1.0.
"cpu" is double precision. It bounds what the GPU can reach: MuJoCo Warp follows the 4.1 contact code in single precision.
"warp" steps one world on the GPU, 0.25 ms at a time, because servo, jaw and wrist drives act between any two steps and
exist only as host code. The host steps the same state beside it, which gives the monitors the contacts, forces and sensors
of that state, and then takes over the position and speed the GPU found. Its record also says how far a single GPU step is
from a host step. With "ticks" a run ends early (5 ms each): then it has no verdict and is only good for timing.
The other entries time what a GPU can be good for here, the first two against one CPU: ``speed`` many copies of one real model at
once, ``reach`` inverse kinematics of many poses, ``pictures`` a view of the hand.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import pickle
import subprocess
import sys
import tempfile
import time

import numpy as np

from . import check

ROOT = Path(__file__).resolve().parents[1]
WRONG_END = {"place", "work", "release"}        # no run with one of these has the right end state in error_test_runs.csv, all others do


def reference():
    """The interpreter with MuJoCo 3.3.7: this one, or the project's when this is the GPU lane's."""
    import mujoco as mj
    from simq import gpu
    return sys.executable if mj.__version__ == "3.3.7" else str(gpu.HOME.parent / "venv/bin/python")


def other(command, python, env=None):
    out = subprocess.run(["/usr/bin/env", python, "-B", "-s", "-m", "rig.versus", *command], cwd=ROOT, env=env, text=True,
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if out.returncode:
        raise RuntimeError(out.stdout[-3000:])


def plan(p, path):
    """Under 3.3.7: the program of a request and the injected errors of each condition, or a refusal, as a pickle."""
    prog, room, seed = check.planned(p, fast=True)
    with open(path, "wb") as f:
        pickle.dump((prog, {c: check.injected(room, seed, c) for c in p["conditions"]}), f)


class WarpStepper:
    name = "warp"

    def __init__(self, robot):
        import mujoco_warp as mw
        import warp as wp
        self.wp, self.r = wp, robot
        m, v = robot.m, robot.v
        self.model = mw.put_model(m)
        self.model.opt.deterministic = int(mw.DeterminismType.CONTACTS | mw.DeterminismType.CONSTRAINT)
        self.state = d = mw.put_data(m, v, nworld=1, nconmax=192, njmax=512)
        self.up = wp.zeros(m.nu + m.nv, dtype=wp.float32, pinned=True, device="cpu")
        self.down = wp.zeros(2 * m.nv + m.nq + m.na, dtype=wp.float32, pinned=True, device="cpu")
        self.put, self.get = self.up.numpy(), self.down.numpy()
        wrong = self.wrong = wp.zeros(1, dtype=wp.int32)
        sent, back = wp.zeros_like(self.up, device=d.qpos.device), wp.zeros_like(self.down, device=d.qpos.device)

        def one():
            wp.copy(sent, self.up)
            wp.copy(d.ctrl.flatten(), sent, count=m.nu)
            wp.copy(self.model.dof_frictionloss.flatten(), sent, src_offset=m.nu, count=m.nv)
            mw.step(self.model, d)
            n = 0
            for x, size in ((d.qpos, m.nq), (d.qvel, m.nv), (d.qacc_warmstart, m.nv), (d.act, m.na)):
                if size:
                    wp.copy(back, x.flatten(), dest_offset=n, count=size)
                n += size
            wp.launch(_worst, 1, inputs=[d.overflow, wrong])
            wp.copy(self.down, back)
        self.load()
        one()
        wp.synchronize()
        with wp.ScopedCapture() as capture:
            one()
        self.graph = capture.graph
        self.load()
        self.steps, self.jump, self.jumps = 0, np.zeros(2), 0
        self.seconds = 0.

    def load(self):
        d, v = self.state, self.r.v
        for k in ("qpos", "qvel", "act", "qacc_warmstart"):
            if getattr(v, k).size:
                getattr(d, k).assign(getattr(v, k)[None].astype(np.float32))
        self.wrong.zero_()

    def block(self, i, n):
        import mujoco as mj
        r, wp = self.r, self.wp
        m, v = r.m, r.v
        for j in range(i, i + n):
            r.guides.before()
            r.wrist.drive.update(j)
            self.put[:m.nu], self.put[m.nu:] = v.ctrl, m.dof_frictionloss
            t = time.perf_counter()
            wp.capture_launch(self.graph)
            wp.synchronize()
            self.seconds += time.perf_counter() - t
            mj.mj_step(m, v)
            q, u, w, a = np.split(self.get.astype(float), np.cumsum([m.nq, m.nv, m.nv]))
            self.jump = np.maximum(self.jump, (np.abs(q - v.qpos).max(), np.abs(u - v.qvel).max()))
            v.qpos[:], v.qvel[:], v.qacc_warmstart[:], v.act[:] = q, u, w, a
            self.steps += 1
            r.wrist.sample()
            r.guides.observe(j * r.dt)

    def report(self):
        if self.wrong.numpy()[0]:
            raise RuntimeError(f"A buffer on the GPU was too small, code {self.wrong.numpy()[0]}")
        return dict(gpu_ms_per_step=round(1000 * self.seconds / max(1, self.steps), 4),
                    one_step_apart=dict(position=float(self.jump[0]), speed=float(self.jump[1])))


def _kernels():
    import warp as wp

    @wp.kernel
    def worst(code: wp.array(dtype=wp.int32), out: wp.array(dtype=wp.int32)):
        wp.atomic_max(out, 0, code[0])
    return worst


class Positions:
    """qpos at every tick, to say where two paths part."""
    def __init__(self):
        self.rows = []

    def __call__(self, robot, *_):
        self.rows.append(robot.v.qpos.copy())


def play(p, path, stepper, ticks=None, observers=()):
    """Every condition of a job on this interpreter's MuJoCo."""
    import mujoco as mj
    with open(path, "rb") as f:
        prog, setups = pickle.load(f)
    rows = []
    for name, setup in setups.items():
        row = {k: p[k] for k in ("block", "index", "task", "cell")} | dict(condition=name, mujoco=mj.__version__)
        rows.append(row)
        if prog is None:
            row.update(refused=True, strict_pass=0, end_state_right=0, events=["refused"])
            continue
        made = []
        t = time.perf_counter()
        robot, score, loop = check.execute(prog, setup, stepper, observers, touch=lambda r, player: made.append(shorten(r, ticks)))
        m = score["metrics"]
        row.update(stepper=robot.stepper.name, steps=robot.i, loop_s=round(loop, 2), sim_s=round(time.perf_counter() - t, 2),
                   assets_sha256=score["assets_sha256"])
        if made[0]:
            row["cut_short"] = True
        else:
            row.update(strict_pass=int(score["outcome"] == "pass"), end_state_right=int(not WRONG_END & set(score["events"])), events=score["events"], end_mm=float(m.get("end_mm", np.nan)),
                       final_sha256=m.get("final_sha256"))
        if hasattr(robot.stepper, "report"):
            row.update(robot.stepper.report())
    return rows


def shorten(robot, ticks):
    if ticks and ticks * robot.count < robot.limit:
        robot.limit = ticks * robot.count
        return True
    return False


def compiled():
    """rig/kernel.c for this interpreter's MuJoCo, built on first use."""
    import mujoco as mj
    from . import kernel
    if not (ROOT / ".local/native" / mj.__version__ / "kernel.so").exists():
        subprocess.run(["bash", "native/build.sh", "--strict", "kernel"], cwd=ROOT, check=True, env=dict(os.environ, PYTHON=sys.executable))
    return kernel.CStepper


def folder():
    return tempfile.TemporaryDirectory(dir=os.environ.get("SIMQ_OUT"))


def cpu(p):
    """A CPU job of the queue: 3.3.7 plans, then 4.1.0 plays with the GPU hidden. p is a request, or several as "requests"."""
    from simq import gpu
    if "requests" in p:
        return dict(runs=[r for q in p["requests"] for r in cpu(q)["runs"]])
    with folder() as tmp:
        plan(p, tmp + "/plan.pickle")
        Path(tmp, "job.json").write_text(json.dumps(p))
        other(["play", tmp], gpu.python(), dict(gpu.environment(ROOT), CUDA_VISIBLE_DEVICES=""))
        return dict(runs=json.loads(Path(tmp, "rows.json").read_text()))


def planned_elsewhere(p, tmp):
    Path(tmp, "job.json").write_text(json.dumps(p))
    other(["plan", tmp], reference())
    return tmp + "/plan.pickle"


def warp(p):
    """A GPU job: the lane's interpreter plays on Warp and, when the run is cut short, on its own CPU as well."""
    import mujoco_warp  # noqa: F401  before any timing
    global _worst
    _worst = _kernels()
    with folder() as tmp:
        path, a, b = planned_elsewhere(p, tmp), Positions(), Positions()
        t = time.perf_counter()
        rows = play(p, path, WarpStepper, p.get("ticks"), (a,))
        out = dict(runs=rows, wall_s=round(time.perf_counter() - t, 2))
        if p.get("ticks"):
            out["host"] = play(p, path, compiled(), p["ticks"], (b,))
            out["apart_max"] = float(max(np.abs(x - y).max() for x, y in zip(a.rows, b.rows)))
        return out


def speed(p):
    """Copies of one real model at the states of its own run: world-steps per second on one CPU and on the GPU, with the
    commands of each state held for "steps" steps. No drive or audit code runs between the steps."""
    import mujoco as mj
    import mujoco_warp as mw
    import warp as wp
    global _worst
    _worst = _kernels()
    steps, keys = p.get("steps", 20), ("qpos", "qvel", "act", "ctrl", "qacc_warmstart")
    taken, models = [], []

    def take(robot, *_):
        if not models:
            models.append((robot.m, robot.m.dof_frictionloss.copy()))
        taken.append([getattr(robot.v, k).copy() for k in keys] + [robot.m.dof_frictionloss.copy()])
    with folder() as tmp:
        path = planned_elsewhere(dict(p, conditions=["base"]), tmp)
        play(dict(p, conditions=["base"]), path, compiled(), None, (take,))
    m = models[0][0]
    v = mj.MjData(m)

    def pick(n):
        rows = [taken[k] for k in np.linspace(0, len(taken) - 1, n).astype(int)]
        return [np.stack([r[k] for r in rows]) for k in range(len(keys) + 1)]

    def host(states):
        out = []
        t = time.perf_counter()
        for row in zip(*states):
            for k, x in zip(keys, row):
                getattr(v, k)[:] = x
            m.dof_frictionloss[:] = row[-1]
            mj.mj_step(m, v, steps)
            out.append(v.qpos.copy())
        return np.stack(out), time.perf_counter() - t
    out = dict(p, states=len(taken), nv=m.nv, ngeom=m.ngeom, table=[])
    for n in p["worlds"]:
        states = pick(n)
        want, seconds = host(states)
        seconds = min([seconds, *(host(states)[1] for _ in range(2))])
        t = time.perf_counter()
        model = mw.put_model(m)
        model.dof_frictionloss = wp.array(states[-1].astype(np.float32), dtype=wp.float32)
        d = mw.put_data(m, mj.MjData(m), nworld=n, nconmax=192, njmax=512)
        wrong = wp.zeros(1, dtype=wp.int32)

        def load():
            for k, x in zip(keys, states):
                if x.size:
                    getattr(d, k).assign(x.astype(np.float32))

        def one():
            mw.step(model, d)
            wp.launch(_worst, n, inputs=[d.overflow, wrong])
        load()
        one()
        with wp.ScopedCapture() as capture:
            one()
        setup, times = time.perf_counter() - t, []
        for _ in range(5):
            load()
            wp.synchronize()
            t = time.perf_counter()
            for _ in range(steps):
                wp.capture_launch(capture.graph)
            got = d.qpos.numpy()
            times.append(time.perf_counter() - t)
        gap = np.abs(got - want).max(axis=1)
        out["table"].append(dict(worlds=n, setup_s=round(setup, 2), gpu_steps_s=round(n * steps / float(np.median(times))),
                                 cpu_steps_s=round(n * steps / seconds), overflow=int(wrong.numpy()[0]),
                                 apart_median=float(np.median(gap)), apart_max=float(gap.max())))
    return out


def draw(p, path):
    """Colour and depth pictures from 18 cm above the right hand's pads, along the program of a request."""
    import mujoco as mj
    from OpenGL import GL
    taken = []

    def take(robot, t, *_):
        taken.append((robot.m, robot.v.qpos.copy()))
    play(dict(p, conditions=["base"]), path, compiled(), None, (take,))
    m = taken[0][0]
    v, view = mj.MjData(m), mj.MjvCamera()
    view.distance, view.elevation = .18, -60.
    pads = [m.geom(k).id for k in ("alpad", "arpad")]
    out = dict(size=[p["width"], p["height"]], pictures=p["pictures"])
    with mj.Renderer(m, p["height"], p["width"]) as r:
        out["renderer"] = GL.glGetString(GL.GL_RENDERER).decode()
        for kind in ("colour", "depth"):
            (r.enable_depth_rendering if kind == "depth" else r.disable_depth_rendering)()
            seconds, total = 0., 0.
            for n, k in enumerate(np.linspace(0, len(taken) - 1, p["pictures"] + 5).astype(int)):
                v.qpos[:] = taken[k][1]
                mj.mj_kinematics(m, v)
                mj.mj_camlight(m, v)
                view.lookat[:] = v.geom_xpos[pads].mean(axis=0)
                t = time.perf_counter()
                r.update_scene(v, view)
                image = r.render()
                if n >= 5:
                    seconds += time.perf_counter() - t
                    total += float(image.mean())
            out[kind] = dict(ms=round(1000 * seconds / p["pictures"], 3), mean=total / p["pictures"])
    return out


def pictures(p):
    """The same pictures drawn by the GPU and by Mesa, which uses the processor's own graphics if it has any: see "renderer"."""
    p = dict(dict(width=640, height=480, pictures=100), **p)
    with folder() as tmp:
        path = planned_elsewhere(dict(p, conditions=["base"]), tmp)
        gpu = draw(p, path)
        Path(tmp, "job.json").write_text(json.dumps(p))
        other(["draw", tmp], sys.executable, dict(os.environ, CUDA_VISIBLE_DEVICES="",
                                                  __EGL_VENDOR_LIBRARY_FILENAMES="/usr/share/glvnd/egl_vendor.d/50_mesa.json"))
        return dict(p, gpu=gpu, mesa=json.loads(Path(tmp, "rows.json").read_text()))


def reach(p):
    """Inverse kinematics of p["poses"] random hand poses for both arms and elbow branches: the numpy solver of fable on one
    CPU against its copy on the GPU, cx/ik_warp.py, with transfers. Collisions are not part of it."""
    os.environ["CX_GPU_GUARDED"] = "1"          # the lane is the guard
    from cx import ik_bench, ik_warp
    from fable import kin
    from . import planning
    arms = planning.skill_for(dict(block="homesone", index=4))[1].w.arms
    low, high = [.1, -.7, .3, -np.pi, -.8, -np.pi, -.1], [1.1, .7, 1.4, np.pi, 1.65, np.pi, .4]
    n = p["poses"] // 8 * 8
    arrays = dict(stations=np.random.default_rng(1).uniform(low, high, (n, 7)), counts=np.full(n // 8, 8, dtype=np.int32),
                  geometry=np.array([[a.side, a.link, a.shoulder, a.x0, a.offset, *a.lower, *a.upper] for a in (arms["a"], arms["b"])]))
    screen, times = ik_warp.Screen(arrays), {}
    for turn in range(6):
        for name, f in (("cpu", lambda: ik_bench.vector(kin, arrays)), ("gpu", lambda: screen.run(arrays, True)),
                        ("gpu_line_minimum", lambda: screen.run(arrays, False))):
            t = time.perf_counter()
            found = f()[0]
            if turn:                            # the first turn only warms up
                times.setdefault(name, []).append(time.perf_counter() - t)
            if name == "cpu":
                want = found
            elif not (same := ik_bench.compare(want, found))["passed"]:
                raise RuntimeError(f"{name}: {same}")
    return dict(p, solutions=4 * n, reachable=int((want["margin"] >= 0).sum()), largest_difference=same["maxima"],
                ms={k: round(1000 * float(np.median(v)), 2) for k, v in times.items()})


def rows(conditions, block="homesone"):
    """One job per request with every asked condition that the error test ran for it."""
    jobs = {}
    with open(check.CSV) as f:
        for r in csv.DictReader(f):
            if r["block"] == block and r["condition"] in conditions:
                jobs.setdefault((r["task"], r["cell"], block, int(r["index"])), []).append(r["condition"])
    return [dict(task=t, cell=c, block=b, index=i, conditions=v) for (t, c, b, i), v in jobs.items()]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="do", required=True)
    j = sub.add_parser("jobs")
    j.add_argument("--conditions", default="base,firstbuild,mid,pos10", help='or "all"')
    j.add_argument("--without", default="", help="conditions to leave out")
    j.add_argument("--pack", type=int, default=1, help="requests per job, for the entry cpu")
    for name in ("plan", "play", "draw"):       # the other half of a job, in the other interpreter
        sub.add_parser(name).add_argument("folder")
    a = ap.parse_args()
    if a.do == "jobs":
        with open(check.CSV) as f:
            known = {r["condition"] for r in csv.DictReader(f)}
        asked = (known if a.conditions == "all" else set(a.conditions.split(","))) - set(a.without.split(","))
        jobs = rows(asked)
        for n in range(0, len(jobs), a.pack):
            print(json.dumps(dict(requests=jobs[n:n + a.pack]) if a.pack > 1 else jobs[n]))
        return
    p, path = json.loads(Path(a.folder, "job.json").read_text()), a.folder + "/plan.pickle"
    if a.do == "plan":
        plan(p, path)
    else:
        out = draw(p, path) if a.do == "draw" else play(p, path, compiled(), p.get("ticks"))
        Path(a.folder, "rows.json").write_text(json.dumps(out))


if __name__ == "__main__":
    main()
