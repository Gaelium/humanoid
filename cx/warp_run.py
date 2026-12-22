"""An exclusive Warp engineering job under the same isolation and feeder guards as the garment."""
from contextlib import ExitStack, redirect_stderr
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
from uuid import uuid4

from . import co_run, device, epoch_lease, epoch_native, epoch_probe, isolated_device as guarded
from . import cool, isolated_join, quiet, thermal, thermal_epoch
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .place import FILES as PLACE
from .grasp_order import FILES as ORDER
from .stereo_mount import FILES as MOUNT
from .mug_return import FILES as MUG_RETURN
from .reference import ROOT,sha

BASE = thermal_epoch.BASE
PYTHON = ROOT/".local/gpu/bin/python"
LOCKS = guarded.LOCKS
TASKS = {"place":PLACE, "order":ORDER,
         "release":("plate_warp.py","plate_contact.py","rigid.py","rigid_warp.py","PLATE_CONTACT.md"),
         "batch":("plate_batch.py","plate_warp.py","plate_contact.py","rigid.py","rigid_warp.py",
                  "PLATE_CONTACT.md"),
         "dense":("plate_batch.py","plate_warp.py","plate_contact.py","rigid.py","rigid_warp.py",
                  "PLATE_CONTACT.md"),
         "mug":("mug_prediction.py","plate_batch.py","plate_warp.py","plate_contact.py",
                "rigid.py","rigid_warp.py","mug_film.py","replay.py","MUG_PREDICTION.md"),
         "boxes":("trajectory_boxes.py","trajectory_warp.py","box_device.py","box_native.py",
                  "box_warp.py","box_data.py","MUG_ROUTES.md"),
         "watch":("watch_routes.py","watch_warp.py","trajectory_boxes.py","trajectory_warp.py",
                  "box_device.py","box_native.py","box_warp.py","box_data.py","WATCH_ROUTES.md"),
         "sweep":("watch_routes.py","watch_warp.py","trajectory_boxes.py","trajectory_warp.py",
                  "box_device.py","box_native.py","box_warp.py","box_data.py","WATCH_ROUTES.md",
                  "panel_sweep.py","panel_warp.py"),
         "routes":("routes_warp.py","route_control.py","mug_routes.py","ik_warp.py","ik_bench.py",
                   "motion.py","MUG_ROUTES.md")}
PULSES = ("pulse-cup","pulse-block")
TASKS["mountpair"] = MOUNT
for key in ("stemboth","stemitem"):
    TASKS[key] = MUG_RETURN
TASKS["lag"] = ("DELAY.md","delay.py","delay_warp.py","mug_prediction.py","plate_batch.py","plate_contact.py",
                "plate_warp.py","rigid.py","rigid_warp.py","watch_pulse.py","replay.py","join_recovery.py")
TASKS["corridor"] = (*TASKS["sweep"],"arc_warp.py","arc_bound.py","SIDE_CLEARANCE.md")
TASKS["push"] = ("contact_transfer.py","patch_warp.py","patch_fixed.py","CONTACT_TRANSFER.md","plate_contact.py",
                 "rigid.py","rigid_warp.py","plate_warp.py","plate_batch.py")
TASKS["skew"] = (*TASKS["corridor"],"CLOCK_SKEW.md","skew.py","skew_warp.py")
TASKS["timing"] = (*TASKS["skew"],"PANEL_TIMING.md","panel_timing.py","panel_timing_warp.py")
TASKS["top"] = (*TASKS["lag"],"mug_film.py","TOP_CONTACT.md","top_contact.py","top_warp.py")
TASKS["patch"] = (*TASKS["boxes"],"CONTACT_SPAN.md","contact_span.py","CONTACT_PATCH.md",
                  "contact_patch.py","contact_patch_warp.py","join_evidence.py","replay.py")
for key in ("lagblock","lagspoon"):
    TASKS[key] = (*TASKS["lag"],"LAG_TRANSFER.md","lag_panel.py","lag_warp.py","join_watch_read.py")
TASKS["lagbar"] = (*TASKS["lagblock"],"BAR_RESPONSE.md","bar_response.py","bar_transfer.py","BAR_TRANSFER.md")
DESCENT = ("lagdescentboth","lagdescentitem")
for key in DESCENT:
    # Keep MuJoCo and the projection kernel out of supervisor and pre-CUDA startup.
    TASKS[key] = tuple(dict.fromkeys((*TASKS["lagbar"],*MUG_RETURN,"mug_hold.py","mug_opening.py",
                                     "mug_descent.py","mug_descent_warp.py","MUG_DESCENT.md")))
FILMS = ("view-short0","view-short1","view-long1","view-long0")
for key in PULSES:
    TASKS[key] = ("watch_pulse.py","pulse_warp.py","watch_routes.py","plate_batch.py","plate_contact.py",
                  "rigid.py","rigid_warp.py","WATCH_PULSE.md")
for key in FILMS:
    TASKS[key] = ("transfer_film.py","film_audit.py")
LIMIT = 1800.


def command(probe,task):
    return [str(PYTHON),"-B","-s","-m","cx.warp_run",probe,task]


def sources(task):
    return {name:sha(read(ROOT/"cx"/name)) for name in set(
        (*guarded.SOURCES,"warp_run.py","warp_run.sh",*TASKS[task]))}


def worker(key):
    require(re.fullmatch("warp-[a-f0-9]{32}",key))
    folder = BASE/key
    meta = json.loads(read(folder/"start.json"))
    task, binding = meta["task"], meta["binding"]
    require(meta["files"] == sources(task) and os.getpgrp() == os.getpid() and
            os.sched_getaffinity(0) == {26} and os.getpriority(os.PRIO_PROCESS,0) == 15 and
            os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0")
    epoch_lease.check(binding,command(meta["proof"]["probe"],task),24,0,LOCKS,folder/"clock.csv",
                      parent=os.getppid())
    for rec,path in zip(binding["locks"],LOCKS,strict=True):
        epoch_lease.opened(rec["fd"],path,os.getpid())
    start = time.time()
    from .cuda_wait import configure
    policy = configure("block")
    if task == "release":
        from .plate_warp import run
    elif task == "batch":
        from .plate_batch import run
    elif task == "dense":
        from .plate_batch import dense_run as run
    elif task == "mug":
        from .mug_prediction import run
    elif task == "routes":
        from .routes_warp import run
    elif task == "boxes":
        from .trajectory_warp import run
    elif task == "watch":
        from .watch_warp import run
    elif task == "sweep":
        from .panel_warp import run
    elif task == "place":
        from .place_warp import run
    elif task == "mountpair":
        from .stereo_draw import run
    elif task == "order":
        from .grasp_warp import run
    elif task in ("stemboth","stemitem"):
        from . import stem_warp
        def run(folder):
            return stem_warp.run(task.removeprefix("stem"),folder)
    elif task == "lag":
        from .delay_warp import run
    elif task == "corridor":
        from .arc_warp import run
    elif task == "push":
        from .patch_fixed import run
    elif task == "skew":
        from .skew_warp import run
    elif task == "timing":
        from .panel_timing_warp import run
    elif task == "top":
        from .top_warp import run
    elif task == "patch":
        from .contact_patch_warp import run
    elif task in ("lagblock","lagspoon"):
        from . import lag_warp
        def run(folder):
            return lag_warp.run(task.removeprefix("lag"),folder)
    elif task == "lagbar":
        from .bar_response import run
    elif task in DESCENT:
        from . import mug_descent
        def run(folder):
            return mug_descent.run(task.removeprefix("lag"),folder)
    elif task in PULSES:
        from . import pulse_warp
        def run(folder):
            return pulse_warp.run(task.removeprefix("pulse-"),folder)
    elif task in FILMS:
        from . import transfer_film
        def run(folder):
            return transfer_film.run(task.removeprefix("view-"),folder)
    else:
        raise ValueError(task)
    result = run(folder)
    save(folder/"result.json",dict(task=task,start=start,stop=time.time(),policy=policy,work=result))


def launch(probe,task):
    require(task in TASKS and os.sched_getaffinity(0) == {24,26} and
            os.getpriority(os.PRIO_PROCESS,0) == 0 and not os.environ.get("LIBGL_ALWAYS_SOFTWARE")
            and os.environ.get("CUDA_VISIBLE_DEVICES") != "" and BASE.resolve() == BASE)
    def stop(*_):
        raise KeyboardInterrupt()
    for sig in (signal.SIGHUP,signal.SIGTERM):
        signal.signal(sig,stop)
    with ExitStack() as stack:
        locks = [stack.enter_context(device.exclusive(path)) for path in LOCKS]
        epoch_native.preflight()
        proof = epoch_probe.verified(probe)
        nv = device.prepare()
        stack.callback(nv.nvmlShutdown)
        dev = nv.nvmlDeviceGetHandleByIndex(0)
        guarded.ready(nv,dev)
        os.sched_setaffinity(0,{24})
        watch, counts = thermal_epoch.counters()
        require(counts == proof["counters"])
        folder = BASE/("warp-"+uuid4().hex)
        folder.mkdir(mode=0o700)
        path = folder/"clock.csv"
        stream = stack.enter_context(path.open("xb",buffering=0))
        binding = epoch_lease.bind(locks,stream)
        cmd = command(probe,task)
        def check():
            epoch_lease.check(binding,cmd,24,0,LOCKS,path,parent=os.getpid())
        check()
        clock = isolated_join.Clock(stream,thermal.sensors(),check,watch)
        clock.load = guarded.Feeder(anchor=quiet.anchor_for(JOBS))
        print("Isolated Warp",folder.name,task,"measuring five cool minutes",flush=True)
        try:
            minutes = clock.admission()
            initial = guarded.ready(nv,dev)
            check()
            watch.check(time.monotonic(),final=True)
            start = dict(command=cmd,task=task,binding=binding,proof=proof,admission=minutes,ratio=7.,
                         prefix=clock.seal(),initial=initial,files=sources(task),timeout=LIMIT,start=time.time())
            save(folder/"start.json",start)
            env = dict(os.environ,CX_GPU_GUARDED="1",CUDA_VISIBLE_DEVICES="0",MUJOCO_GL="disable",
                       OMP_NUM_THREADS="1",OPENBLAS_NUM_THREADS="1",MKL_NUM_THREADS="1",NUMEXPR_NUM_THREADS="1")
            if task in FILMS:
                env.update(PYOPENGL_PLATFORM="egl",TMPDIR=str(ROOT/".local/cxcloth"))
            if task=="mountpair":
                env.update(PYOPENGL_PLATFORM="egl",MUJOCO_GL="egl",TMPDIR=str(ROOT/".local/cxcloth"))
            clock.deadline = time.monotonic()+LIMIT
            with (folder/"device.csv").open("x",newline="") as log, (folder/"worker.log").open("x") as out, \
                    redirect_stderr(out):
                cmd_worker = ["taskset","-c","26","nice","-n","15",
                              *cool.watched([str(PYTHON),"-u","-B","-s","-m","cx.warp_run",folder.name])]
                proc = subprocess.Popen(cmd_worker,stdout=out,stderr=subprocess.STDOUT,env=env,cwd=ROOT,
                        start_new_session=True,pass_fds=tuple(f.fileno() for f in locks))
                try:
                    clock.load.bind(proc)
                    meter = guarded.Meter(nv,dev,clock)
                    status = device.supervise(proc,nv,dev,clock.paths,JOBS/"pause",co_run.Feedback(log,clock.load),
                            rendering=task in FILMS or task=="mountpair",lanes=meter,light=True,
                            counters=watch,load=clock.load,meter=meter)
                finally:
                    if proc.poll() is None:
                        thermal.notify(proc,signal.SIGKILL)
                        proc.wait(timeout=8.)
            watch.check(time.monotonic(),final=True)
            check()
            end = time.time()
            require(status == 0 and end-start["start"] <= LIMIT and thermal_epoch.counters()[1] == counts
                    and start["files"] == sources(task) and (folder/"result.json").is_file())
            seal = dict(stop=end,status=status,clock=clock.seal(),counters=counts,cpu_ns=clock.load.budget.cpu_ns,
                        files={p:sha(read(folder/p)) for p in ("start.json","device.csv","worker.log","result.json")})
        except BaseException as exc:
            save(folder/"stopped.json",dict(stop=time.time(),error=str(exc),clock=clock.seal()))
            raise
        save(folder/"end.json",seal)
        print("Warp execution ended",folder.name,"wall",end-start["start"],flush=True)


if __name__ == "__main__":
    require(Path(sys.prefix) == ROOT/".local/gpu")
    if len(sys.argv) == 2:
        worker(sys.argv[1])
    else:
        label, action = sys.argv[1:]
        launch(label,action)
