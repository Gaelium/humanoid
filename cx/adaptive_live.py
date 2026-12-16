"""Single-use native timing control for cxpace04. Never attaches to an existing job."""
import json
import os
import signal
import subprocess
import sys
import time

from . import adaptive, adaptive_meter as meter, adaptive_replay as replay, cool, device, pace_trial, quiet, thermal
from .adaptive import check
from .reference import ROOT, CHECKPOINT, git, sha

FOLDER = replay.BASE/"timing"
JOBS = FOLDER.parent.parent
LOCKS = (ROOT/".local/accelerator.lock",JOBS/"cpu.lock")
FORWARD = ROOT/"cx/results/cxpace04_forward.json"
SOURCES = ("cx/adaptive_meter.py","cx/adaptive_live.py","cx/adaptive_check.md","tests/test_cx_adaptive_meter.py",
           "cx/frozen.py","cx/replay.py","cx/worker.py","cx/panel.py","cx/forward.py","cx/reference.py",
           "cx/thermal.py","cx/heat_probe.py","cx/stats.py","cx/archive.py",
           "cxsense/tape.py",*replay.SOURCES,*(f"cx/{name}" for name in pace_trial.BIND))


def identity():
    check(FOLDER.resolve()==FOLDER)
    record = replay.evaluate(True)
    proof = replay.read(FORWARD)
    check(record["live_test_candidate"] and json.loads(proof)==json.loads(json.dumps(record))
          and replay.read(adaptive.REPORT)==git("show","HEAD:cx/results/cxpace02_native.json")
          and proof==git("show","HEAD:cx/results/cxpace04_forward.json"))
    hashes = {k:sha(replay.read(ROOT/k)) for k in SOURCES}
    check(all(value==sha(git("show","HEAD:"+k)) for k,value in hashes.items()))
    check(not git("diff","--name-only",CHECKPOINT,"--","robot","scripts","scenes")
          and json.loads(replay.read(adaptive.REPORT))["binding"]["guard"]==pace_trial.fingerprint())
    return dict(batch="cxpace04",phase="timing",files=hashes,forward_sha256=sha(proof),
                authority=adaptive.RECEIPT,order=list(meter.ORDER))


def inherited():
    opened = set()
    for name in os.listdir("/proc/self/fd"):
        try:
            obj = os.fstat(int(name))
            if os.get_inheritable(int(name)):
                opened.add((obj.st_dev,obj.st_ino))
        except OSError:
            continue
    check(all((p.stat().st_dev,p.stat().st_ino) in opened for p in LOCKS)
          and os.environ.get("CUDA_VISIBLE_DEVICES")=="" and os.environ.get("MUJOCO_GL")=="disable"
          and os.getppid()==json.loads(replay.read(FOLDER/"start.json"))["guard_pid"]
          and os.getpgrp()==os.getpid())


def reference(case):
    """Every original qualification repeat on the same case had the same physical and tape digests."""
    rows = adaptive.qualification(replay.read(adaptive.REPORT))["rows"]
    keys = ("result_sha256","control_sha256","frames","duration","tape_sha256","credit")
    accepted = [{k:r[k] for k in keys} for r in rows if r["case"]==case]
    check(len(accepted)==8 and all(r==accepted[0] for r in accepted))
    return accepted[0]


def digest(row):
    from .worker import compact
    return sha(compact({k:v for k,v in row.items() if k not in ("batch","run","sim_s","plan_s")}).encode())


def verify_action(record,case):
    from .replay import unpack
    prior = reference(case)
    row,film = record["row"],record["tape"]
    check(record["case"]==case and row["task"]==case and digest(row)==prior["result_sha256"]
          and record["control_sha256"]==prior["control_sha256"]
          and film["sha256"]==prior["tape_sha256"] and film["frames"]==prior["frames"]
          and row["duration"]==prior["duration"] and row["credited"]==prior["credit"])
    unpack(FOLDER,dict(tape=film,duration=row["duration"]))
    return dict(case=case,**prior,start=record["start"],end=record["end"],
                wall_s=record["wall_s"],cpu_s=record["cpu_s"],plan_s=row["plan_s"])


def worker():
    inherited()
    import mujoco as mj
    from . import frozen, rooms, worker as journal
    from .pace_work import CONTROLS,anchored
    from cxsense import tape
    check(mj.__version__=="3.3.7")
    frozen.activate()
    from fable import execute
    choices = {j.key:j for j in rooms.schedule()[0]}
    for i,case in enumerate(meter.ORDER):
        name,control = CONTROLS[case]
        original, = anchored(JOBS/"cxrooms02/completed"/(name+".json"),control)["rows"]
        check(digest(original)==reference(case)["result_sha256"] and choices[name].variant=="B")
        journal.store(FOLDER/f"begin-{i:02d}.json",dict(index=i,case=case,utc=journal.now()))
        start,cpu = time.monotonic(),time.process_time()
        with tape.record(execute,FOLDER/"tapes",case) as films:
            row, = rooms.trial(choices[name],"cxrooms02")
        film, = films
        check(digest(row)==digest(original))
        end = time.monotonic()
        record = dict(start=start,end=end,wall_s=end-start,cpu_s=time.process_time()-cpu,
                      row=row,tape=film,control_sha256=control,index=i,case=case)
        journal.store(FOLDER/f"row-{i:02d}.json",record)
        verify_action(record,case)
        print("Timing control",i+1,"of",len(meter.ORDER),flush=True)


def run():
    check(not FOLDER.exists() and not device.external_busy() and
          any(s.startswith(b"Elapsed ") for s in replay.read(replay.LOG).splitlines()))
    registration = identity()
    def cancel(*args):
        raise KeyboardInterrupt()
    for signum in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(signum,cancel)
    with device.exclusive(LOCKS[0]) as gpu, device.exclusive(LOCKS[1]) as cpu:
        sensors = thermal.sensors()
        load = quiet.Reader(anchor=quiet.anchor_for(JOBS))
        cool.wait_for_start(sensors,JOBS/"pause",load=load)
        cool.Maintenance.preflight()
        counters = cool.core_watch.ThrottleWatch()
        check(len(counters.baseline)>0 and not device.external_busy())
        FOLDER.mkdir()
        pace_trial.save(FOLDER/"start.json",dict(registration=registration,guard_pid=os.getpid(),
                        revision=git("rev-parse","HEAD").decode().strip(),utc=time.time(),
                        cpus=len(counters.baseline)))
        env = dict(os.environ,CUDA_VISIBLE_DEVICES="",MUJOCO_GL="disable",OPENBLAS_NUM_THREADS="1",
                   OMP_NUM_THREADS="1",NUMEXPR_NUM_THREADS="1",MKL_NUM_THREADS="1",
                   PYTHONDONTWRITEBYTECODE="1",LIBGL_ALWAYS_SOFTWARE="1",LP_NUM_THREADS="1")
        with (FOLDER/"samples.bin").open("xb") as out,(FOLDER/"guard.csv").open("x",newline="") as log:
            active = meter.Meter(replay.read(adaptive.REPORT),out)
            child = subprocess.Popen([sys.executable,"-B","-s","-m","cx.adaptive_live","worker"],
                    cwd=ROOT,env=env,start_new_session=True,pass_fds=(gpu.fileno(),cpu.fileno()))
            code = cool.supervise(child,sensors,log,light=True,load=load,counters=counters,meter=active)
        counters.check(time.monotonic(),final=True)
        check(code==0)
        pace_trial.save(FOLDER/"complete.json",dict(code=code,final_throttle_check=True,
                        inputs=files(),telemetry=active.complete()))


def files():
    return {p.name:sha(replay.read(p)) for p in FOLDER.iterdir() if p.name not in ("complete.json","tapes")}


def report():
    start = json.loads(replay.read(FOLDER/"start.json"))
    record = json.loads(replay.read(FOLDER/"complete.json"))
    check(start["registration"]==identity() and record["inputs"]==files() and
          record["code"]==0 and record["final_throttle_check"] and start["cpus"]>0)
    measured = meter.reconstruct(replay.read(adaptive.REPORT),replay.read(FOLDER/"samples.bin"))
    check(json.loads(json.dumps(measured))==record["telemetry"])
    actions = []
    for i,case in enumerate(meter.ORDER):
        row,mark = (json.loads(replay.read(FOLDER/f"{prefix}-{i:02d}.json")) for prefix in ("row","begin"))
        check(row["index"]==mark["index"]==i and mark["case"]==case)
        actions.append(verify_action(row,case))
    check(len(list(FOLDER.glob("row-*.json")))==len(list(FOLDER.glob("begin-*.json")))==
          len(list((FOLDER/"tapes").glob("*.npz")))==len(meter.ORDER))
    timing = meter.compare(measured,actions)
    t0 = measured.pop("start")
    measured.pop("end")
    measured["steps"] = [(round(t-t0,4),r) for t,r in measured["steps"]]
    for act in actions:
        for k in ("start","end"):
            act[k] = round(act[k]-t0,4)
    return dict(batch="cxpace04",source=start["revision"],registered=start["registration"],
                cpus=start["cpus"],guard_sha256=record["inputs"]["guard.csv"],
                samples_sha256=record["inputs"]["samples.bin"],unchanged=14,additional_task_rows=0,
                measurements=measured,actions=actions,timing=timing)


def main():
    mode, = sys.argv[1:]
    check(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15)
    if mode=="run":
        run()
    elif mode=="worker":
        worker()
    elif mode=="report":
        cool.MODULES += ("cx.adaptive_live",)
        sys.argv[1:] = ["--light","cx.adaptive_live","read"]
        cool.main()
    else:
        check(mode=="read" and os.environ.get("CUDA_VISIBLE_DEVICES")=="")
        print(json.dumps(report(),sort_keys=True,allow_nan=False,indent=2))


if __name__=="__main__":
    main()
