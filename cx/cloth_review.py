"""Verify an isolated cxcloth15 result with the original CPU frame and score reader."""
from contextlib import ExitStack
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
from uuid import uuid4

from . import cool, device, device_evidence, epoch_lease, epoch_native, epoch_read
from . import garment_epoch, isolated_join, isolated_read, thermal, thermal_epoch, twin_read
from .co_report import read
from .co_run import require
from .feed import save
from . import cuff_lift
from .garment_load import FOLDER, table
from .reference import ROOT, sha

BASE = thermal_epoch.BASE
LOCKS = epoch_read.LOCKS
LIMIT = 1200.
PYTHON = ROOT/".local/gpu/bin/python"
SOURCES = ("cloth_review.py", "cloth_review.sh", "isolated_join.py", "isolated_read.py",
           "epoch_lease.py", "epoch_read.py", "device_evidence.py", "garment_epoch.py",
           "cool.py", "core_watch.py", "thermal_epoch.py", "quiet.py", "gpu_usage.py", "garment_stop.py")


def files(source):
    if source["cell"] in garment_epoch.PAIR_CELLS:
        return SOURCES+garment_epoch.pair_for(source["cell"]).FILES
    return SOURCES+cuff_lift.FILES if source["cell"] == cuff_lift.CELL else SOURCES


def selection(key):
    """A review is tied to one terminal run, independent of its duration qualification."""
    require(re.fullmatch("physics-[0-9a-f]{32}", key))
    path = BASE/key
    require(path.resolve() == path and not (path/"stopped.json").exists())
    record = read(path/"review.json")
    review = json.loads(record)
    require(review["batch"] == "cxthermal22" and review["mode"] == "device" and
            review["guard"] == key and review["native"] is None)
    end = json.loads(epoch_read.checked(path, "end.json", review["end_sha256"]))
    cell, stage = review["cell"], review["stage"]
    require((stage == "grip" and cell == "long0") or (stage == "full" and cell in (*table.ORDER,cuff_lift.CELL))
            or (stage,cell) in garment_epoch.REGISTERED)
    report = epoch_read.checked(garment_epoch.directory(cell,FOLDER), stage+".json", review["result"])
    require(json.loads(report)["phase"] == stage and json.loads(report)["cell"]["cell"] == cell)
    return dict(key=key, review=sha(record), cell=cell, stage=stage, report=review["result"],
                telemetry=end["guard_sha256"])


def agree(source, jobs, audit, raw, proof):
    cell, stage = source["cell"], source["stage"]
    require(jobs and sha(raw) == source["report"] and jobs[-1]["guard_sha256"] == source["telemetry"]
            and jobs[-1]["schedule"]["registration"] == "cxthermal22"
            and jobs[-1]["schedule"]["mode"] == "isolated" and jobs[-1]["schedule"]["native"] is None)
    table.fixed(proof)
    if cell in garment_epoch.PAIR_CELLS:
        return garment_epoch.pair_for(cell).check(cell,stage,raw,audit,jobs,proof)
    if cell == cuff_lift.CELL:
        require(stage == "full")
        return cuff_lift.check(raw,audit,jobs,proof)
    return table.check(proof, cell, stage, raw, audit, jobs)


def score(folder):
    """This child has no simulator entry point. Only read an already terminal stage."""
    from cxcloth import transfer
    start = garment_epoch.load(folder/"start.json")
    source = start["source"]
    key, stage, cell = (source[k] for k in ("key", "stage", "cell"))
    binding = start["binding"]
    require(source == selection(key) and os.getpgrp() == os.getpid() and
            os.sched_getaffinity(0) == {26} and os.getpriority(os.PRIO_PROCESS,0) == 15)
    epoch_lease.check(binding, command(key, start["trace"]), 24, 0, LOCKS,
                      folder/"clock.csv", parent=os.getppid())
    for rec, lock in zip(binding["locks"], LOCKS, strict=True):
        epoch_lease.opened(rec["fd"], lock, os.getpid())
    before = time.process_time()
    require(device_evidence.verify(key) == garment_epoch.load(BASE/key/"review.json"))
    if cell in garment_epoch.PAIR_CELLS:
        audit = garment_epoch.pair_for(cell).audit(cell,stage)
    elif cell == cuff_lift.CELL:
        audit = cuff_lift.audit()
    else:
        with transfer.configured():
            audit = transfer.audit(cell, stage)
    jobs = garment_epoch.jobs(cell, stage)
    raw = read(garment_epoch.directory(cell,FOLDER)/(stage+".json"))
    proof = garment_epoch.load(ROOT/"cxcloth/results/cxcloth15_setup.json")
    checked = agree(source, jobs, audit, raw, proof)
    save(folder/"audit.json", audit)
    save(folder/"jobs.json", jobs)
    save(folder/"result.json", dict(verified=checked, cpu_s=time.process_time()-before))


def command(key, trace):
    return [str(PYTHON), "-B", "-s", "-m", "cx.cloth_review", key, trace]


def confirm_clock(raw, start, stop):
    rows = isolated_read.decode(raw)
    n = start["prefix"]["samples"]
    require(0 < n < len(rows)-1)
    prior, work = rows[:n], rows[n:]
    require(all(r["paused"] for r in prior) and any(not r["paused"] for r in work)
            and epoch_lease.recent(prior, prior[-1]["t"]) == start["minutes"])
    require(0 <= start["start"]-prior[-1]["utc"] <= 1 and
            start["start"] <= work[0]["utc"] and 0 <= stop-work[-1]["utc"] <= 1. and
            0 < stop-start["start"] <= LIMIT+1)
    return dict(peak_C=max(r["package"] for r in work), worker_C=max(r["lane"] for r in work),
                supervisor_C=max(r["guard"] for r in work), samples=len(work),
                wall_s=stop-start["start"])


def verify(folder):
    require(folder.parent == BASE and folder.resolve() == folder and
            re.fullmatch("audit-[a-f0-9]{32}", folder.name) and not (folder/"stopped.json").exists())
    end = garment_epoch.load(folder/"end.json")
    require(end["status"] == 0 and set(end["files"]) ==
            {"start.json", "audit.json", "jobs.json", "result.json", "thermal.csv", "stderr.log", "stdout.log"})
    for name, expected in end["files"].items():
        epoch_read.checked(folder, name, expected)
    start = garment_epoch.load(folder/"start.json")
    source = start["source"]
    key = source["key"]
    screen = thermal_epoch.idle(start["trace"])
    require(screen["screened"] and start["idle"] == screen["sha256"] and
            screen["last_counters"] == start["counters"] and screen["end"] < start["binding"]["utc"])
    require(start["command"] == command(key,start["trace"]) and source == selection(key) and
            set(start["files"]) == set(files(source)) and start["counters"] == end["counters"])
    epoch_read.validate_binding(start["binding"], folder/"clock.csv", LOCKS, end["boot_sha256"])
    path = folder/"clock.csv"
    raw = isolated_read.clock_prefix(path,end["clock"])
    prefix = isolated_read.clock_prefix(path,start["prefix"])
    require(raw.startswith(prefix) and len(raw) == path.stat().st_size)
    clock = confirm_clock(raw,start,end["stop"])
    duty = epoch_read.transitions(folder)
    require(abs(duty["logged_s"]-clock["wall_s"]) < 5.7 and
            start["start"] <= duty["first"]+.002 and duty["last"] <= end["stop"]+.002)
    audit, jobs, result = [garment_epoch.load(folder/(name+".json")) for name in ("audit","jobs","result")]
    trial = read(garment_epoch.directory(source["cell"],FOLDER)/(source["stage"]+".json"))
    proof = garment_epoch.load(ROOT/"cxcloth/results/cxcloth15_setup.json")
    require(agree(source, jobs, audit, trial, proof) == result["verified"] and
            0 < result["cpu_s"] <= clock["wall_s"])
    return dict(guard=folder.name, source=source, clock=clock, end_sha256=sha(read(folder/"end.json")),
                verified=result["verified"], cpu_s=result["cpu_s"], unsuspended_pct=duty["unsuspended_pct"])


def launch(key, trace):
    require(os.sched_getaffinity(0) == {24,26} and os.getpriority(os.PRIO_PROCESS,0) == 0)
    source = selection(key)
    old = garment_epoch.load(ROOT/"cx/results/cxtwin01_drawer.json")
    require(old["eligible"] and old == twin_read.drawer(old["folder"]))
    def interrupt(*_):
        raise KeyboardInterrupt()
    for sig in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,interrupt)
    with ExitStack() as stack:
        locks = [stack.enter_context(device.exclusive(p)) for p in LOCKS]
        epoch_native.preflight()
        idle = thermal_epoch.admit_idle(trace)
        for p in BASE.glob("audit-*/start.json"):
            if garment_epoch.load(p)["source"]["key"] == key:
                require(not (p.parent/"end.json").exists(), "Numerical audit already complete")
        os.sched_setaffinity(0,{24})
        watch, counters = thermal_epoch.counters()
        require(counters == idle["last_counters"])
        folder = BASE/("audit-"+uuid4().hex)
        folder.mkdir(mode=0o700)
        path = folder/"clock.csv"
        stream = stack.enter_context(path.open("xb",buffering=0))
        binding = epoch_lease.bind(locks,stream)
        def check():
            epoch_lease.check(binding,command(key,trace),24,0,LOCKS,path,parent=os.getpid())
        check()
        clock = isolated_join.Clock(stream,thermal.sensors(),check,watch)
        print("Exclusive CPU frame audit", folder.name, key, flush=True)
        try:
            minutes = clock.admission()
            watch.check(time.monotonic(),final=True)
            check()
            require(source == selection(key))
            save(folder/"start.json",dict(binding=binding,command=command(key,trace),source=source,trace=trace,
                 files={p:sha(read(ROOT/"cx"/p)) for p in files(source)},minutes=minutes,prefix=clock.seal(),
                 counters=counters,idle=idle["sha256"],start=time.time()))
            clock.deadline = time.monotonic()+LIMIT
            cmd = ["taskset","-c","26","nice","-n","15",
                   *cool.watched([str(PYTHON),"-B","-s","-m","cx.cloth_review",folder.name])]
            with (folder/"stdout.log").open("x") as out, (folder/"stderr.log").open("x") as err, \
                    (folder/"thermal.csv").open("x") as thermal_log:
                proc = subprocess.Popen(cmd, cwd=ROOT, start_new_session=True, stdout=out, stderr=err,
                                        pass_fds=tuple(lock.fileno() for lock in locks))
                try:
                    status = cool.supervise(proc,clock.paths,thermal_log,light=True,counters=watch,
                                            load=clock.load,meter=clock)
                finally:
                    if proc.poll() is None:
                        thermal.notify(proc,signal.SIGKILL)
                        proc.wait(timeout=8.)
            clock.idle()
            check()
            watch.check(time.monotonic(),final=True)
            require(status == 0 and counters == thermal_epoch.counters()[1])
            end = dict(stop=time.time(),status=status,counters=counters,boot_sha256=thermal_epoch.boot(),
                       clock=clock.seal(),files={p.name:sha(read(p)) for p in folder.iterdir() if p != path})
        except BaseException as exc:
            save(folder/"stopped.json",dict(error=str(exc),stop=time.time(),clock=clock.seal()))
            raise
        save(folder/"end.json",end)
        print(json.dumps(verify(folder),indent=2,sort_keys=True,allow_nan=False))


if __name__ == "__main__":
    require(Path(sys.prefix) == ROOT/".local/gpu" and os.environ.get("CUDA_VISIBLE_DEVICES") == ""
            and os.environ.get("MUJOCO_GL") == "disable")
    args = sys.argv[1:]
    if len(args) == 1:
        require(re.fullmatch("audit-[0-9a-f]{32}",args[0]))
        score(BASE/args[0])
    else:
        launch(*args)
