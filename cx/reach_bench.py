"""cxreach01 native side. No CUDA context, implicit interpreter switching or socket listener."""
import argparse
import gc
import json
import os
from functools import partial
import platform
import resource
from time import perf_counter, process_time
from uuid import uuid4

import numpy as np

from . import frozen, panel, plan_bench, reach
from .reference import ROOT, FABLE, sha, git
from .reach_pipe import Endpoint, ask, end
from .worker import store, now

BATCH = "cxreach01"
OUT = ROOT/".local/cxjobs"/BATCH
METHODS = "VNG"
SEEDS = panel.PLAN[:9]
FILES = ("REACH.md", "reach.py", "reach_pipe.py", "reach_launch.py", "reach_bench.py",
         "ik_panel.py", "ik_warp.py", "motion.py", "panel.py", "plan_bench.py")


def order():
    return [(seed, method) for i, seed in enumerate(SEEDS)
            for method in METHODS[i%3:]+METHODS[:i%3]]


def smoke(kin, engine):
    rng = np.random.default_rng(750610)
    arms = {tag:kin.Arm(side, .365, .235, .04, .113,
                         np.array([.17, -2.8, -2.8, -2.95, -1.1, -3.]),
                         np.array([1.36, 2.8, 2.8, 2.95, 1.62, 3.]))
            for tag,side in zip("ab", (1, -1))}
    packets = []
    for n in (1, 2, 17, 128, 3):
        a = rng.uniform([.1,-.53,.11,-4.,-1.5,-4.,-.1],
                        [1.,.53,1.44,4.,1.65,4.,.15], (2*n, 7))
        a[::2, 6] = a[1::2, 6]
        values, cpu, ms = engine(reach.geometry(arms), a)
        control = reach.vector(kin, arms, a)
        report = reach.checked(values, control)
        if (report["max_error"] > 1.e-9 or report["changed"] or report["skip_changed"]
                or not ms > 0 or not cpu > 0):
            raise ValueError("Different synthetic endpoint decision")
        packets.append(dict(lines=4*n, kernel_ms=ms, service_cpu_s=cpu, **report))
    return packets


def identity(subset, jobs, *, report=False):
    import mujoco as mj
    if (mj.__version__ != "3.3.7" or os.environ.get("CUDA_VISIBLE_DEVICES") != ""
            or len(os.sched_getaffinity(0)) != 1 or not (report or os.environ.get("CX_REACH_NATIVE"))):
        raise RuntimeError("Use the native planner inside the registered supervisor")
    return dict(batch=BATCH, fable=FABLE, subset=subset, order=[list(x) for x in order()],
                python=platform.python_version(), numpy=np.__version__, mujoco=mj.__version__,
                files={s:sha((ROOT/"cx"/s).read_bytes()) for s in FILES},
                cases={str(seed):job.case for seed,job in jobs.items()})


def trial(job, method, engine):
    # Same binding, counters and clock boundaries as cx.plan_bench.plan_trial.
    from cxsense.loads import command, encode
    from fable import g7
    from robot import home_domain, ledger
    if method == "V":
        row, = plan_bench.plan_trial(job)
        row.update(screening={}, audit={})
        return row
    case = dict(job.case, mode="M")
    room = home_domain.conditions(case)
    info = {k:case[k] for k in ("seed", "task", "cell", "index", "block")}
    info.update(mode="plan", configuration=method, source=os.environ["FABLE_SOURCE"],
                room=sha(ledger.canonical(room).encode()))
    gc.collect()
    start, cpu = perf_counter(), process_time()
    skill = g7.skill_for(case, room, {})
    gate = reach.install(skill, engine if method == "G" else None)
    program = skill.plan()
    info.update(cpu=process_time()-cpu, wall=perf_counter()-start)
    assets = sha(skill.w.xml.encode())
    binding = dict(case=case, room=info["room"], assets=assets)
    info.update(search=skill.summary(), witnesses=sha(encode(skill.witness)),
                rng=sha(encode(skill.p.rng.bit_generator.state)), calls=skill.p.calls,
                checks=skill.w.checks, assets=assets, planned=program is not None,
                program=None if program is None else command(program, binding),
                cache=dict(skill.static_checks.stats), screening=dict(gate.stats, wall_s=gate.total),
                audit=gate.audit())
    for key in ("duration", "effort", "gap", "screen", "notes"):
        info[key] = getattr(program, key, None)
    return g7.plain(info)


def session(mode, connection):
    subset = frozen.activate()
    from fable import kin
    engine = partial(ask, connection)
    smoke_rows = smoke(kin, engine)
    print("Shadow smoke", sum(x["lines"] for x in smoke_rows), max(x["max_error"] for x in smoke_rows))
    if mode == "smoke":
        return
    entries, first = panel.jobs("cxplan01")
    jobs = {e.case["seed"]:e for e in entries[:first] if e.variant == "V"}
    spec = identity(subset, jobs)
    if OUT.resolve() != OUT or tuple(jobs) != SEEDS:
        raise ValueError("Inconsistent inputs")
    OUT.mkdir(exist_ok=mode == "resume")
    source = OUT/"manifest.json"
    if mode == "run":
        store(source, spec)
    elif json.loads(source.read_bytes()) != json.loads(json.dumps(spec)):
        raise ValueError("Require the identical registration")
    done = OUT/"completed"
    start = OUT/"starts"
    done.mkdir(exist_ok=True)
    start.mkdir(exist_ok=True)
    tasks = [(s,m,f"{m}-{s}") for s,m in order()]
    seen = {p.stem for p in done.glob("*.json")}
    if seen != {t[-1] for t in tasks[:len(seen)]} or len(seen) == len(tasks):
        raise ValueError("Unexpected, missing or already completed requests")
    attempt = uuid4().hex
    revision = git("rev-parse", "HEAD").decode().strip()
    store(OUT/f"run-{attempt}.json", dict(started=now(), revision=revision, smoke=smoke_rows, mode=mode))
    for seed, method, stem in tasks[len(seen):]:
        marker = dict(seed=seed, method=method, started=now(), attempt=attempt)
        store(start/f"{stem}-{attempt}.json", marker)
        result = trial(jobs[seed], method, engine)
        peak = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
        store(done/f"{stem}.json", dict(**marker, finished=now(), peak_kib=peak, result=result))
        print(stem, round(result["wall"], 4), result["search"]["tried"], flush=True)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("mode", choices=("run", "resume", "smoke"))
    cli.add_argument("connection", type=int, nargs=2)
    args = cli.parse_args()
    with Endpoint(*args.connection) as pipe:
        try:
            session(args.mode, pipe)
        finally:
            end(pipe)
