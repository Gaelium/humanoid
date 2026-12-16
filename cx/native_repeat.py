"""Repeat the native ladder once with a monotonic idle window and stricter coverage."""
import fcntl
import json
import os
import signal
import subprocess
import sys
import time
from uuid import uuid4

from . import cool, pace_trial as trial, quiet, thermal
from .reference import ROOT, git, sha

ORIGINAL = ROOT/".local"/"cxjobs"/"cxpace01"
BASE = ORIGINAL.parent/"cxpace02"


def until(start,clock=time.monotonic,rest=time.sleep):
    while (remaining:=15.-(clock()-start))>0:
        rest(min(.02,remaining))


def pin():
    primary = ROOT/"cx/results/cxpace01_cpu_04.json"
    if trial.BASE!=ORIGINAL:
        raise RuntimeError("Require fresh process and original registration")
    prior = trial.history("cpu")
    if (prior!=json.loads(primary.read_bytes()) or len(prior["rows"])!=4
            or prior["steps"][0]["failures"]!=["work-temperature-3"] or prior["approved"]!=7):
        raise ValueError("Different previous series")
    # Set only the private trial directory in this process. No priority,
    # sensor, hold logic, history, timing criteria or admission rule changes.
    trial.BASE = BASE
    return dict(original=sha(primary.read_bytes()),guard=trial.fingerprint(),
                additions={name:sha((ROOT/"cx"/name).read_bytes()) for name in
                           ("native_repeat.py","PACING_REPEAT.md")})


def verify(source,*,create=False):
    if BASE.resolve()!=BASE:
        raise ValueError("Unexpected redirected experiment")
    stamp = BASE/"registration.json"
    if create and not BASE.exists():
        BASE.mkdir()
        trial.save(stamp,dict(source=source,revision=git("rev-parse","HEAD").decode().strip()))
    if trial.loads(stamp)["source"]!=source:
        raise ValueError("Changed replication")


def work():
    from .pace_work import native
    index = int(os.environ["CX_PACE_INDEX"])
    folder = BASE/"cpu"/f"{index:02d}"
    meta = trial.loads(folder/"start.json")
    if (os.environ.get("CUDA_VISIBLE_DEVICES")!="" or os.sched_getaffinity(0)!={28}
            or any(meta[k]!=v for k,v in trial.entry("cpu",index).items())
            or meta["source"]!=trial.fingerprint() or (folder/"result.json").exists()):
        raise ValueError("Unregistered repetition")
    run = native(meta["case"],folder)
    idle,initial = time.monotonic(),time.process_time()
    until(idle)
    start,cpu = time.monotonic(),time.process_time()
    if cpu-initial>.05:
        raise RuntimeError("Idle control used excessive CPU")
    values = run()
    end = time.monotonic()
    trial.save(folder/"result.json",dict(**values,idle=idle,start=start,end=end,
               wall_s=end-start,idle_cpu_s=cpu-initial,cpu_s=time.process_time()-cpu))


def exposure(samples,clock):
    peak = max(samples,key=lambda v:v["package"])
    t0,start,end = (clock[k] for k in ("idle","start","end"))
    section = ("setup" if peak["t"]<t0 else "idle" if peak["t"]<start
               else "work" if peak["t"]<=end else "exit")
    return dict(job_s=round(samples[-1]["t"]-samples[0]["t"],3),
                idle_s=round(start-t0,3),peak_C=peak["package"],phase=section,
                worker_at_peak_C=peak["worker"],after_rest_s=round(peak["after_rest_s"],3),
                off_at_peak=round(peak["off"],3),
                highs=sum(v["package"]>=85 for v in samples),
                resting_highs=sum(v["package"]>=85 and v["after_rest_s"]>=2. for v in samples))


def report(mode):
    p = trial.history(mode)
    measured = []
    for row in p["rows"]:
        folder = trial.BASE/mode/f'{row["index"]:02d}'
        samples = [json.loads(s) for s in (folder/"samples.jsonl").read_bytes().splitlines()]
        result = trial.loads(folder/"result.json")
        if any(row[k]!=v for k,v in trial.summarize(result,samples).items()):
            raise ValueError("Different exposure or outcome")
        measured.append(exposure(samples,result))
    veto = [i for i,s in enumerate(measured) if s["peak_C"]>=90.]
    return dict(batch=trial.BASE.name,primary=p,full_exposure=measured,whole_run_veto=veto)


def accepted(p):
    primary = p["primary"]
    if (p["batch"]!=BASE.name or p["whole_run_veto"] or not primary["steps"]
            or len(primary["rows"])%4 or primary["approved"]==7):
        raise RuntimeError("No qualified native replication")


def launch(source):
    folder = BASE.parent
    if os.sched_getaffinity(0)!={28} or os.getpriority(os.PRIO_PROCESS,0)!=15:
        raise RuntimeError("Use taskset 28 and nice 15")
    path = folder/"thermals"/("cxpace02-"+uuid4().hex+".csv")
    if path.resolve()!=path:
        raise RuntimeError("Redirected thermal path")
    def interrupt(*_):
        raise KeyboardInterrupt()
    signal.signal(signal.SIGHUP,interrupt)
    signal.signal(signal.SIGTERM,interrupt)
    env = dict(os.environ,CUDA_VISIBLE_DEVICES="",OPENBLAS_NUM_THREADS="1",
               OMP_NUM_THREADS="1",NUMEXPR_NUM_THREADS="1",MKL_NUM_THREADS="1",
               PYTHONDONTWRITEBYTECODE="1",LIBGL_ALWAYS_SOFTWARE="1",LP_NUM_THREADS="1")
    with (folder/"cpu.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        verify(source,create=True)
        if any(trial.loads(f)["peak_C"]>=90. for f in BASE.glob("cpu/*/exposure.json")):
            raise RuntimeError("Previous full-run temperature veto")
        meter = trial.Meter("cpu",path,True)
        if len(list(BASE.glob("cpu/*/exposure.json")))!=meter.spec["index"]:
            raise RuntimeError("Missing complete exposure")
        load = quiet.Reader(anchor=quiet.anchor_for(folder))
        sensors = thermal.sensors()
        cool.wait_for_start(sensors,folder/"pause",load=load)
        cool.Maintenance.preflight()
        counters = cool.core_watch.ThrottleWatch()
        with path.open("x",newline="") as out:
            meter.begin(env)
            proc = subprocess.Popen([sys.executable,"-B","-s","-m","cx.native_repeat","work"],
                    cwd=ROOT,env=env,start_new_session=True,pass_fds=(lock.fileno(),))
            status = cool.supervise(proc,sensors,out,light=True,load=load,counters=counters,meter=meter)
        status = meter.finish(status)
        if status in (0,3) and (meter.path/"seal.json").exists():
            data = exposure(meter.rows,trial.loads(meter.path/"result.json"))
            trial.save(meter.path/"exposure.json",data)
            print("Full exposure",json.dumps(data,sort_keys=True))
            if data["peak_C"]>=90.:
                return 4
        return status


def main():
    op, = sys.argv[1:]
    if op in ("report","prior","device"):
        # The guard encloses all full-trace decoding.
        cool.MODULES += ("cx.native_repeat",)
        sys.argv[1:] = ["--light","cx.native_repeat","audit-"+op]
        cool.main()
    elif op in ("audit-prior","audit-device"):
        print(json.dumps(report("cloth" if op=="audit-device" else "cpu"),sort_keys=True,indent=2))
    elif op=="work":
        trial.BASE = BASE
        work()
    elif op=="run":
        raise SystemExit(launch(pin()))
    elif op in ("audit-report","public"):
        source = pin()
        verify(source)
        if op=="audit-report":
            print(json.dumps(dict(**report("cpu"),binding=source),sort_keys=True,indent=2))
            return
        p = json.loads((ROOT/"cx/results/cxpace02_native.json").read_bytes())
        accepted(p)
        if p["primary"]!=trial.history("cpu") or p["binding"]!=source:
            raise ValueError("Unreviewed report")
        sys.argv[1:] = ["--qualified","cx.launch","cxrooms02","--resume","--panel","full"]
        cool.main()
    else:
        raise ValueError("Unknown replication command")


if __name__=="__main__":
    main()
