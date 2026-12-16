"""One explicitly registered additional CPU job, with the production worker left untouched."""
import json
import os
import signal
import subprocess
import sys
import time
from uuid import uuid4

from . import co_run as common, cool, core_watch, quiet, thermal, device
from .co_run import JOBS,ROOT,SECOND,require,sha
from .feed import save

BASE = JOBS/"cxtwin01"
TASKS = {"drawer":("cx.twin",480.)}


def reference():
    data = json.loads((ROOT/"cx/results/cxpace02_native.json").read_bytes())
    r = data["primary"]["rows"][0]
    require(not data["whole_run_veto"] and r["case"]=="drawer" and r["ratio"]==7 and
            r["frames"]==361 and abs(r["wall_s"]-117.7183)<.001)
    return r


class Meter:
    ratio = 7.

    def __init__(self,identity,limit,stream):
        self.lanes = core_watch.Lanes(24,26)
        self.pid,self.stream = identity,stream
        self.next = 0.
        self.start = time.monotonic()
        self.deadline = self.start+limit

    def temperature(self):
        self.readings = self.lanes.read()
        self.lanes.check(self.readings)
        return max(self.readings["core_guard"],self.readings["core_worker"])

    def observe(self,now,temp,worker,paused,load):
        w,g = self.readings["core_worker"],self.readings["core_guard"]
        print(f"{now-self.start:.6f},{temp},{w},{g},{int(paused)}",file=self.stream,flush=True)
        require(temp<85. and worker<76. and now<self.deadline and not (JOBS/"pause").exists(),"End complementary CPU work")
        if now>=self.next:
            require(common.native()==self.pid,"Native control ended")
            self.next = now+1.


def prepare(folder,task):
    require(os.getpgrp()==os.getpid() and os.sched_getaffinity(0)=={26}
            and os.getpriority(os.PRIO_PROCESS,0)==15 and os.environ.get("CUDA_VISIBLE_DEVICES")==""
            and folder.parent==BASE and folder.resolve()==folder)
    header = json.loads((folder/"start.json").read_bytes())
    fd = os.fstat(header["lock_fd"])
    require(header["parent"]==os.getppid() and header["name"]==task and
            (fd.st_dev,fd.st_ino)==(SECOND.stat().st_dev,SECOND.stat().st_ino))
    return header


def drawer(folder):
    prepare(folder,"drawer")
    from .pace_work import native
    ref = reference()
    run = native("drawer",folder)
    begin,clock,cpu = time.time(),time.monotonic(),time.process_time()
    values = run()
    wall,elapsed = time.monotonic()-clock,time.process_time()-cpu
    require(all(values[k]==ref[k] for k in
                ("control_sha256","frames","credit","tape_sha256","result_sha256")))
    save(folder/"result.json",dict(begin=begin,end=time.time(),wall_s=wall,cpu_s=elapsed,
                                   values=values,name="drawer",additional_task_rows=0))


def launch(name):
    require(name in TASKS and os.sched_getaffinity(0)=={24,26} and BASE.resolve()==BASE)
    module,limit = TASKS[name]
    def interrupt(*args):
        raise KeyboardInterrupt()
    for sig in (signal.SIGHUP,signal.SIGTERM):
        signal.signal(sig,interrupt)
    with device.exclusive(SECOND) as lock:
        identity = common.native()
        common.ambient()
        os.sched_setaffinity(0,{24})
        paths = thermal.sensors()
        load = quiet.Reader(anchor=quiet.anchor_for(JOBS))
        cool.wait_for_start(paths,JOBS/"pause",load=load)
        cool.Maintenance.preflight()
        counters = core_watch.ThrottleWatch()
        require(counters.baseline and common.native()==identity)
        minute = common.ambient()
        folder = BASE/(name+"-"+uuid4().hex)
        folder.mkdir(parents=True)
        print("CPU companion",folder.name,"native minute",minute,flush=True)
        source = {p:sha((ROOT/"cx"/p).read_bytes()) for p in
                  {"twin.py","cool.py","co_run.py","TWIN.md","twin.sh","pace_work.py",module.split(".")[-1]+".py"}}
        save(folder/"start.json",dict(start=time.time(),first=minute,name=name,timeout=limit,
             parent=os.getpid(),lock_fd=lock.fileno(),files=source))
        env = dict(os.environ,CUDA_VISIBLE_DEVICES="",OPENBLAS_NUM_THREADS="1",
                   OMP_NUM_THREADS="1",NUMEXPR_NUM_THREADS="1",MKL_NUM_THREADS="1",
                   PYTHONDONTWRITEBYTECODE="1",LIBGL_ALWAYS_SOFTWARE="1",LP_NUM_THREADS="1")
        with (folder/"thermal.csv").open("x") as out,(folder/"samples.csv").open("x") as stream:
            meter = Meter(identity,limit,stream)
            proc = subprocess.Popen(["taskset","-c","26","nice","-n","15",sys.executable,"-B","-s","-m",
                                     module,folder.name],env=env,cwd=ROOT,start_new_session=True,pass_fds=(lock.fileno(),))
            try:
                status = cool.supervise(proc,paths,out,light=True,counters=counters,load=load,meter=meter)
            finally:
                if proc.poll() is None:
                    thermal.notify(proc,signal.SIGKILL)
                    proc.wait(timeout=8.)
        counters.check(time.monotonic(),final=True)
        require(status==0 and common.native()==identity)
        save(folder/"end.json",dict(stop=time.time(),files={p:sha((folder/p).read_bytes())
               for p in ("result.json","samples.csv","thermal.csv")}))


if __name__=="__main__":
    task, = sys.argv[1:]
    if task=="drawer":
        launch(task)
    else:
        drawer(BASE/task)
