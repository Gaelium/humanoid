"""A single cxcloth15 continuation, with no primary benchmark or secondary worker."""
from contextlib import ExitStack, redirect_stderr
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
from unittest.mock import patch
from uuid import uuid4

from . import co_run, cuff_lift, device, epoch_lease, epoch_native, epoch_probe, garment_epoch, garment_load
from . import cool, isolated_join, quiet, thermal, thermal_epoch
from .co_report import read
from .co_run import JOBS, require
from .feed import save
from .garment_load import FOLDER, table
from .reference import ROOT, sha

BASE = thermal_epoch.BASE
LOGS = epoch_probe.LOGS
LOCKS = isolated_join.LOCKS
SOURCES = ("isolated_device.py", "isolated_device.sh", "garment_epoch.py", "garment_load.py", "device.py",
           "co_run.py", "epoch_probe.py", "isolated_join.py", "epoch_lease.py", "thermal_epoch.py",
           "cool.py", "core_watch.py", "quiet.py", "cuda_wait.py", "garment_stop.py", "gpu_usage.py")
LIMIT = {"grip":6000., "full":12000.}
FIXED = r"fixed7:(audit-[a-f0-9]{32}):(room-[a-f0-9]{32})"


def allow(stage, cell, *, live=None):
    """Equivalent order and numerical gates with explicit mixed-clock receipts."""
    from . import garment_stop
    require((stage, cell) == ("grip","long0") or (stage == "full" and cell in (*table.ORDER,cuff_lift.CELL))
            or (stage,cell) in garment_epoch.REGISTERED)
    prior = []
    found = False
    for meta in BASE.glob("physics-*/start.json"):
        if live is not None and meta.parent == live[0]:
            active = live[1]
            require(not found and active == garment_epoch.load(meta) and
                    (active["stage"],active["cell"]) == (stage,cell) and meta.parent.resolve() == live[0]
                    and not any((meta.parent/k).exists() for k in ("end.json","stopped.json","fresh.json","result.json")))
            registration(active)
            epoch_lease.check(active["binding"],active["command"],24,0,LOCKS,meta.parent/"clock.csv",
                              parent=os.getppid())
            found = True
        elif meta.parent.name == garment_stop.EMPTY:
            garment_stop.no_journal(meta.parent)
        elif (meta.parent/"stopped.json").exists():
            reviewed = garment_stop.receipt(meta.parent)
            if (reviewed["stage"], reviewed["cell"]) == (stage, cell):
                prior.append(reviewed)
        else:
            require((meta.parent/"end.json").is_file(), "Review the prior isolated device interruption")
    require(found == (live is not None),"Missing active device registration")
    prior.sort(key=lambda item:item["stop"])
    if cell in garment_epoch.PAIR_CELLS:
        return garment_epoch.reach_admit(cell,stage,prior)
    if cell == cuff_lift.CELL:
        require(not prior)
        return cuff_lift.admit()
    checkpoint = prior[-1]["prefix"] if prior else None
    path = FOLDER/cell
    headers = {p.name for p in path.glob("*.start.json") if garment_epoch.load(p)["through"] == stage}
    reviewed = {r["run"]+".start.json" for r in prior}
    require(len(reviewed) == len(prior) and reviewed <= headers)
    if stage == "grip":
        garment_load.allow(garment_load.key("run",stage,cell,True))
        require(garment_epoch.load(BASE/"long0-prefix.json") ==
                garment_epoch.load(ROOT/"cx/results/cxthermal21_stop.json")["long0"]["prefix"])
        original = garment_epoch.load(ROOT/".local/review/cxdual02_long0_grip_jobs-c.json")
        require(len(original) == 3 and len(list(path.glob("*.start.json"))) == len(headers) == 3+len(prior)
                and {r["run"]+".start.json" for r in original} == headers-reviewed
                and all(sha(read(path/(r["run"]+".start.json"))) == r["start_sha256"] for r in original))
    else:
        proof = garment_epoch.load(ROOT/"cxcloth/results/cxcloth15_setup.json")
        order = garment_load.ORDER
        k = order.index((stage,cell))
        require(sha(read(ROOT/"cx/results/cxdual01_weave.json")) == garment_load.PAIR)
        for phase, name in order[:k]:
            root = ROOT/"cxcloth/results"
            prefix = "cxcloth15_"+name+"_"+phase
            raw = read(root/(prefix+".json"))
            audit = garment_epoch.load(root/(prefix+"_audit.json"))
            jobs = garment_epoch.load(root/(prefix+"_jobs.json"))
            require(all(row["schedule"]["registration"] in ("cxdual02","cxthermal22") for row in jobs)
                    and raw == read(FOLDER/name/(phase+".json")))
            table.check(proof, name, phase, raw, audit, jobs)
        require(table.panel("grip") == garment_epoch.load(ROOT/"cxcloth/results/cxcloth15_grip_panel.json"))
        for phase, name in order[k:]:
            require(not (FOLDER/name/(phase+".json")).exists())
        require(headers == reviewed)
    blocks = checkpoint["blocks"] if checkpoint else (22 if stage == "grip" else 49)
    require(len(list(path.glob("block-*.npz"))) == blocks)
    require((FOLDER/cell).resolve() == FOLDER/cell and (FOLDER/cell/"registration.json").is_file()
            and not any((FOLDER/cell/f).exists() for f in ("full.json","failed.json",stage+".json")))
    return checkpoint


class Feeder(quiet.Reader):
    """The measured feeder 1:7 budget is always in series with the wall rest policy."""
    budget = None

    def bind(self, proc):
        self.proc = proc
        self.budget = co_run.Budget(co_run.cpu_clock(proc.pid))
        self.charged = time.monotonic()
        self.paused = False

    def hold(self, now):
        busy = super().hold(now)
        if self.budget is None:
            return busy
        try:
            extra = self.budget.charge(now-self.charged, self.paused)
        except OSError:
            if self.proc.poll() is None:
                raise
            extra = True
        self.charged = now
        return busy or extra


class Meter(co_run.Limit):
    """Forward the real lane readings and previous state from device.supervise."""
    def __init__(self, nv, dev, clock):
        super().__init__(nv, dev, clock.load, 7.)
        self.clock = clock

    def read(self):
        self.clock.r = self.clock.lanes.read()
        return self.clock.r

    def check(self, lane):
        self.clock.lanes.check(lane)

    def observe(self, now, temp, worker, paused, load, gpu):
        super().observe(now, temp, worker, paused, load, gpu)
        require(worker == self.clock.r["core_worker"] and paused == load.paused)
        self.clock.observe(now, temp, max(worker, self.clock.r["core_guard"]), paused, load)


def command(probe, stage, cell, audit=None):
    if cell == garment_epoch.GRIP_ONLY:
        require(stage == "grip" and audit is None)
    cmd = [str(ROOT/".local/gpu/bin/python"), "-B", "-s", "-m", "cx.isolated_device", probe, stage, cell]
    if audit is not None:
        require(stage == "full" and (re.fullmatch("audit-[a-f0-9]{32}",audit) or
                (cell in (*garment_epoch.SURFACES,*garment_epoch.APERTURES) and re.fullmatch(FIXED,audit))))
        cmd.append(audit)
    return cmd


def sources(audit,cell=None):
    if cell in garment_epoch.PAIR_CELLS:
        return sources(audit)+garment_epoch.pair_for(cell).FILES
    if cell == cuff_lift.CELL:
        require(audit is not None)
        return sources(audit)+cuff_lift.FILES
    if audit is None:
        return SOURCES
    from .device_pacing import FILES
    return SOURCES+FILES


def registration(meta):
    pacing = meta.get("pacing",{})
    audit = pacing.get("fixed7",pacing.get("audit"))
    if "pacing" in meta:
        require(isinstance(audit,str) and ("fixed7" in pacing) == bool(re.fullmatch(FIXED,audit))
                and ("fixed7" in pacing) != ("audit" in pacing))
    if meta["cell"] in garment_epoch.PAIR_CELLS:
        require((meta["stage"],meta["cell"]) in garment_epoch.REGISTERED and
                (audit is not None) == (meta["stage"] == "full"))
    require(("pacing" not in meta or audit is not None) and set(meta["files"]) == set(sources(audit,meta["cell"]))
            and meta["command"] == command(meta["proof"]["probe"],meta["stage"],meta["cell"],audit)
            and meta["ratio"] == 7.)
    return audit


def worker(key):
    require(re.fullmatch("physics-[a-f0-9]{32}", key))
    folder = BASE/key
    meta = garment_epoch.load(folder/"start.json")
    audit = registration(meta)
    selected = meta["command"]
    require(meta["files"] == {name:sha(read(ROOT/"cx"/name)) for name in sources(audit,meta["cell"])}
            and os.getpgrp() == os.getpid() and
            os.sched_getaffinity(0) == {26} and os.getpriority(os.PRIO_PROCESS, 0) == 15 and
            os.environ.get("CX_GPU_GUARDED") == "1" and os.environ.get("CUDA_VISIBLE_DEVICES") == "0"
            and Path(sys.prefix) == ROOT/".local/gpu")
    epoch_lease.check(meta["binding"], selected, 24, 0, LOCKS, folder/"clock.csv", parent=os.getppid())
    for expected, rec in zip(LOCKS, meta["binding"]["locks"], strict=True):
        epoch_lease.opened(rec["fd"], expected, os.getpid())
    begin, cpu = time.time(), time.process_time()
    from cxcloth import transfer
    stage, cell = meta["stage"], meta["cell"]
    if cell in garment_epoch.PAIR_CELLS:
        require(meta["checkpoint"] == allow(stage,cell,live=(folder,meta)))
        if "prefix" in meta["checkpoint"]:
            require(garment_epoch.verify_chain(cell=cell) == meta["checkpoint"]["prefix"],
                    "Changed a reviewed garment state")
    elif cell == cuff_lift.CELL:
        require(stage == "full" and meta["checkpoint"] == cuff_lift.admit())
    elif meta.get("checkpoint"):
        require(garment_epoch.verify_chain(cell=cell) == meta["checkpoint"], "Changed reviewed blocks")
    elif stage == "grip":
        require(garment_epoch.verify_chain(at_restart=True) == garment_epoch.load(BASE/"long0-prefix.json"))
    watch = transfer.worker.Watch
    step = garment_load.stamps(folder, stage, watch.step)
    extra = {}
    if audit is not None:
        from .device_pacing import measured
        extra["marks"] = []
        step = measured(step,extra["marks"])
    with patch.object(sys, "argv", ["cxcloth.transfer", stage, cell, "--resume"]), \
            patch.object(watch, "step", step):
        if cell in garment_epoch.PAIR_CELLS:
            garment_epoch.pair_for(cell).execute(cell,stage)
        elif cell == cuff_lift.CELL:
            cuff_lift.execute()
        else:
            transfer.main()
    raw = read(garment_epoch.directory(cell)/(stage+".json"))
    report = json.loads(raw)
    require(report["cell"]["cell"] == cell and report["phase"] == stage
            and report["clock"] == table.END[stage]*60)
    save(folder/"result.json", dict(cell=cell, stage=stage, run=report["run"], report_sha256=sha(raw),
                                    start=begin, stop=time.time(), cpu_s=time.process_time()-cpu, **extra))


def ready(nv, dev):
    info = device.read(nv, dev)
    device.guard(info, True)
    require(info["free"] >= 5376 and info["temp"] <= 60 and
            not nv.nvmlDeviceGetCurrentClocksThrottleReasons(dev) & nv.nvmlClocksThrottleReasonHwThermalSlowdown)
    return info


def launch(probe, stage, cell, audit=None):
    cmd = command(probe,stage,cell,audit)
    require(cell != cuff_lift.CELL or audit is not None)
    if cell in garment_epoch.PAIR_CELLS:
        require((stage,cell) in garment_epoch.REGISTERED and (audit is not None) == (stage == "full"))
    require(os.sched_getaffinity(0) == {24,26} and os.getpriority(os.PRIO_PROCESS, 0) == 0 and
            Path(sys.prefix) == ROOT/".local/gpu" and os.environ.get("CUDA_VISIBLE_DEVICES") != ""
            and not os.environ.get("LIBGL_ALWAYS_SOFTWARE") and LOGS.resolve() == LOGS and BASE.resolve() == BASE)
    def stop(*_):
        raise KeyboardInterrupt()
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    with ExitStack() as stack:
        locks = [stack.enter_context(device.exclusive(path)) for path in LOCKS]
        epoch_native.preflight()
        proof = epoch_probe.verified(probe)
        if cell == garment_epoch.GRIP_ONLY:
            from . import core_watch, device_pacing, garment_stop
            device_pacing.caps()
            cap_check = core_watch.capped_policies()
            reviewed = garment_stop.receipt(BASE/garment_stop.TRAVEL)
            require(reviewed["review_boot"] == proof["boot_sha256"] and reviewed["trace"] == proof["trace"])
        extra = {}
        if audit is not None:
            from . import device_pacing
            device_pacing.caps()
            extra["pacing"] = device_pacing.authorize(audit,proof)
        checkpoint = allow(stage, cell)
        nv = device.prepare()
        stack.callback(nv.nvmlShutdown)
        dev = nv.nvmlDeviceGetHandleByIndex(0)
        ready(nv, dev)
        os.sched_setaffinity(0, {24})
        watch, counts = thermal_epoch.counters()
        require(counts == proof["counters"])
        uid = uuid4().hex
        folder = BASE/("physics-"+uid)
        folder.mkdir(mode=0o700)
        path = folder/"clock.csv"
        stream = stack.enter_context(path.open("xb", buffering=0))
        binding = epoch_lease.bind(locks, stream)
        def check():
            epoch_lease.check(binding, cmd, 24, 0, LOCKS, path, parent=os.getpid())
            if cell == garment_epoch.GRIP_ONLY:
                cap_check()
        check()
        clock = isolated_join.Clock(stream, thermal.sensors(), check, watch)
        clock.load = Feeder(anchor=quiet.anchor_for(JOBS))
        label = f"cloth-garment-{cell}-{stage}-resume"
        guard = JOBS/"device"/(label+"-"+uid+".csv")
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S")
        log = LOGS/f"gpu-{label}-{stamp}-{os.getpid()}.log"
        require(guard.resolve() == guard and log.resolve() == log)
        print("Isolated device", folder.name, "measuring five cool minutes", flush=True)
        try:
            prior = clock.admission()
            if cell == garment_epoch.GRIP_ONLY:
                device_pacing.caps()
            if audit is not None:
                device_pacing.caps()
                require(extra["pacing"] == device_pacing.authorize(audit,proof))
            before = ready(nv, dev)
            check()
            watch.check(time.monotonic(), final=True)
            start = dict(command=cmd, binding=binding, proof=proof, stage=stage, cell=cell, guard=guard.name,
                         log=log.name, admission=prior, prefix=clock.seal(), initial=before, ratio=7.,
                         checkpoint=checkpoint,
                         timeout=LIMIT[stage], files={f:sha(read(ROOT/"cx"/f)) for f in sources(audit,cell)},
                         start=time.time(), **extra)
            save(folder/"start.json", start)
            env = dict(os.environ, CX_GPU_GUARDED="1", CUDA_VISIBLE_DEVICES="0", PYOPENGL_PLATFORM="egl",
                       MUJOCO_GL="disable", OMP_NUM_THREADS="1", OPENBLAS_NUM_THREADS="1", MKL_NUM_THREADS="1",
                       NUMEXPR_NUM_THREADS="1", PYTHONDONTWRITEBYTECODE="1")
            clock.deadline = time.monotonic()+LIMIT[stage]
            with guard.open("x", newline="") as csv, log.open("x") as out, redirect_stderr(out):
                print("Preflight", label, guard.name, nv.nvmlDeviceGetName(dev),
                      nv.nvmlSystemGetDriverVersion(), json.dumps(before), file=out, flush=True)
                fixed = "fixed7" in extra.get("pacing",{})
                if audit is not None:
                    print("Fixed wall admission" if fixed else "Adaptive wall admission",audit,file=out,flush=True)
                worker_cmd = ["taskset","-c","26","nice","-n","15",
                              *cool.watched([sys.executable,"-u","-B","-s","-m","cx.isolated_device",folder.name])]
                proc = subprocess.Popen(worker_cmd, stdout=out, stderr=subprocess.STDOUT,
                        env=env, cwd=ROOT, start_new_session=True, pass_fds=tuple(f.fileno() for f in locks))
                try:
                    clock.load.bind(proc)
                    meter = (Meter(nv,dev,clock) if audit is None else
                             device_pacing.Meter(nv,dev,clock,folder,fixed=fixed))
                    status = device.supervise(proc,nv,dev,clock.paths,JOBS/"pause",co_run.Feedback(csv,clock.load),
                                lanes=meter,light=True,counters=watch,load=clock.load,meter=meter)
                finally:
                    if proc.poll() is None:
                        thermal.notify(proc,signal.SIGKILL)
                        proc.wait(timeout=8.)
            watch.check(time.monotonic(), final=True)
            check()
            end = time.time()
            if audit is not None or cell == garment_epoch.GRIP_ONLY:
                device_pacing.caps()
            require(start["files"] == {f:sha(read(ROOT/"cx"/f)) for f in sources(audit,cell)})
            require(status == 0 and end-start["start"] <= LIMIT[stage] and thermal_epoch.counters()[1] == counts)
            seal = dict(stop=end, clock=clock.seal(), counters=counts, cpu_ns=clock.load.budget.cpu_ns,
                        guard_sha256=sha(read(guard)), log_sha256=sha(read(log)),
                        files={p.name:sha(read(p)) for p in folder.glob("*.json")})
        except BaseException as exc:
            save(folder/"stopped.json", dict(stop=time.time(), error=str(exc), clock=clock.seal(),
                 guard=guard.name, log=log.name, files={p.name:sha(read(p)) for p in folder.glob("*.json")}))
            raise
        save(folder/"end.json", seal)
        print("Guard ended", folder.name, "await independent CPU audit", flush=True)


if __name__ == "__main__":
    if len(sys.argv) == 2:
        worker(sys.argv[1])
    else:
        launch(*sys.argv[1:])
