"""Bounded complementary GPU experiment. The existing CPU guard is a read-only prerequisite."""
from contextlib import ExitStack
import ctypes
from functools import lru_cache
import json
import os
from pathlib import Path
import signal
import sys
import subprocess
import time
from uuid import uuid4

from . import cool, core_watch, device, quiet, thermal
from .reference import ROOT, sha

JOBS = ROOT/".local/cxjobs"
ACTIVE = ROOT/".local/cx01/jobs/cxpace02-public-a.log"
GPU_LOCK = ROOT/".local/accelerator.lock"
SECOND = JOBS/"companion.lock"
TASKS = {"plate":("cx.co_plate",240.,7.)}


def require(valid,message="Unsupported complementary workload"):
    if not valid:
        raise RuntimeError(message)


def owner(row,key):
    fields = row.split()
    if len(fields)!=8 or fields[1:4]!=["FLOCK","ADVISORY","WRITE"] or fields[6:]!=["0","EOF"]:
        return
    a,b,c = fields[5].split(":")
    if (int(a,16),int(b,16),int(c))==key:
        return int(fields[4])


def birth(folder):
    return int((folder/"stat").read_bytes().rpartition(b") ")[2].split()[19])


@lru_cache(maxsize=1)
def initial_holder(path,key):
    """Discover once using the global list. Every poll verifies an actual locked descriptor."""
    found = {p for s in Path("/proc/locks").read_text().splitlines() if (p:=owner(s,key)) is not None}
    require(len(found)==1,"Require the active native CPU lease")
    pid, = found
    folder = Path("/proc")/str(pid)
    descriptors = [f.name for f in (folder/"fd").iterdir() if os.readlink(f)==str(path)]
    require(len(descriptors)==1,"Native lease lacks a unique descriptor")
    return pid,descriptors[0],birth(folder)


def direct(text,key,pid):
    locks = [owner(row[5:].strip(),key) for row in text.splitlines() if row.startswith("lock:")]
    require(locks==[pid],"Missing or changed advisory lock on the native descriptor")


def native():
    """Read the existing native lease without taking, changing or inheriting it."""
    path = JOBS/"cpu.lock"
    require(path.resolve()==path)
    st = path.stat()
    key = (os.major(st.st_dev),os.minor(st.st_dev),st.st_ino)
    pid,fd,stamp = initial_holder(path,key)
    folder = Path("/proc")/str(pid)
    require(os.readlink(folder/"fd"/fd)==str(path) and birth(folder)==stamp,"Replaced native supervisor")
    direct((folder/"fdinfo"/fd).read_text(),key,pid)
    cmd = (folder/"cmdline").read_bytes().split(b"\0")
    require(cmd[1:]==[b"-B",b"-s",b"-m",b"cx.native_repeat",b"public",b""] and
            (folder/"cwd").resolve()==ROOT and os.sched_getaffinity(pid)=={28}
            and os.getpriority(os.PRIO_PROCESS,pid)==15,"Wrong native supervisor")
    return pid


def ambient():
    require(ACTIVE.resolve()==ACTIVE)
    text = ACTIVE.read_text()
    lines = text.splitlines()
    require(lines[1]=="Pacing cpu 2 qualified" and "Restore 1:7" in text and "Elapsed " not in text)
    windows = [json.loads(x.split(" ",3)[3]) for x in lines if x.startswith("Production minute 7 ")]
    require(len(windows)>=5 and all(r["p95_C"]<=65 and r["peak_C"]<85 and
            r["worker_C"]<=68 and r["other"]<=1.25 for r in windows[-5:]),"Need five cool minutes")
    return len(windows)+45


def cpu_clock(pid):
    out = ctypes.c_int()
    f = ctypes.CDLL(None).clock_getcpuclockid
    f.argtypes = (ctypes.c_int,ctypes.POINTER(ctypes.c_int))
    f.restype = ctypes.c_int
    err = f(pid,ctypes.byref(out))
    if err:
        raise OSError(err,os.strerror(err))
    return lambda:time.clock_gettime_ns(out.value)


class Budget:
    """Require measured worker CPU time ≤1/8 in addition to wall pacing. No saved idle credit."""
    def __init__(self,clock):
        self.clock = clock
        self.cpu_ns,self.debt = 0,0.

    def charge(self,dt,paused):
        end = self.clock()
        require(0<=dt<=1. and end>=self.cpu_ns,"Invalid worker clock")
        c = (end-self.cpu_ns)*1.e-9+(.0 if paused else .001)
        self.debt = max(0.,self.debt+8.*c-dt)
        self.cpu_ns = end
        return self.debt>1.e-9


class Reader:
    """Place an additional hold on our own GPU feeder only."""
    def __init__(self,identity,timeout):
        self.reader = quiet.Reader(anchor=quiet.anchor_for(JOBS))
        self.load = self.reader.load
        self.identity = identity
        self.next = self.started = self.last = None
        self.budget = None
        self.timeout = timeout

    def bind(self,proc):
        self.proc = proc
        self.budget = Budget(cpu_clock(proc.pid))
        self.started = self.last = time.monotonic()
        self.paused = False
        self.next = 0.

    def hold(self,now):
        busy = self.reader.hold(now)
        if self.budget is None:
            return busy
        require(now-self.started<=self.timeout,"Companion time bound")
        if self.next<=now:
            require(native()==self.identity,"Native lease ended")
            self.next = now+1.
        try:
            extra = self.budget.charge(now-self.last,self.paused)
        except (ProcessLookupError,OSError):
            if self.proc.poll() is None:
                raise
            extra = True
        self.last = now
        return busy or extra


class Limit:
    """Add stricter co-execution stops, never relax a legacy cutoff."""
    def __init__(self,nv,dev,reader,ratio):
        self.nv,self.dev,self.reader = nv,dev,reader
        self.ratio = ratio

    def observe(self,now,temp,worker,paused,load,gpu):
        require(load is self.reader)
        mask = self.nv.nvmlDeviceGetCurrentClocksThrottleReasons(self.dev)
        require(not mask & self.nv.nvmlClocksThrottleReasonHwThermalSlowdown,"Device thermal throttle")
        require(temp<85 and worker<76 and gpu["temp"]<74 and gpu["free"]>=2304,
                "End complementary work at the extra thermal or memory threshold")


class Feedback:
    """Observe the delivered run/rest decision on each poll without a second signal handler."""
    def __init__(self,out,reader):
        self.out,self.reader = out,reader

    def write(self,row):
        if not row.startswith("utc,"):
            self.reader.paused = row.split(",",4)[3]=="rest"
        return self.out.write(row)

    def flush(self):
        self.out.flush()


def inherited(folder):
    require(os.getpgrp()==os.getpid() and os.sched_getaffinity(0)=={26}
            and os.getpriority(os.PRIO_PROCESS,0)==15 and os.environ.get("CX_GPU_GUARDED")=="1"
            and os.environ.get("CUDA_VISIBLE_DEVICES")=="0" and Path(sys.prefix)==ROOT/".local/gpu"
            and folder.resolve()==folder and folder.parent==JOBS/"cxdual01"
            and json.loads((folder/"start.json").read_bytes())["parent"]==os.getppid())
    opened = set()
    for s in os.listdir("/proc/self/fd"):
        try:
            obj = os.fstat(int(s))
        except OSError:
            continue
        if os.get_inheritable(int(s)):
            opened.add((obj.st_dev,obj.st_ino))
    require(all((p.stat().st_dev,p.stat().st_ino) in opened for p in (GPU_LOCK,SECOND)))


def launch(name):
    require(name in TASKS and os.sched_getaffinity(0)=={24,26} and JOBS.resolve()==JOBS)
    module,timeout,ratio = TASKS[name]
    def interrupt(*args):
        raise KeyboardInterrupt()
    for sig in (signal.SIGTERM,signal.SIGHUP):
        signal.signal(sig,interrupt)
    with ExitStack() as stack:
        locks = [stack.enter_context(device.exclusive(p)) for p in (GPU_LOCK,SECOND)]
        pid = native()
        first = ambient()
        nv = device.prepare()
        stack.callback(nv.nvmlShutdown)
        os.sched_setaffinity(0,{24})
        dev = nv.nvmlDeviceGetHandleByIndex(0)
        paths,marker = thermal.sensors(),JOBS/"pause"
        lanes = core_watch.Lanes(24,26)
        reader = Reader(pid,timeout)
        cool.wait_for_start(paths,marker,load=reader)
        cool.Maintenance.preflight()
        counters = core_watch.ThrottleWatch()
        initial = device.read(nv,dev)
        device.guard(initial,True)
        require(initial["free"]>=5376 and initial["temp"]<=60 and counters.baseline and native()==pid)
        destination = JOBS/"cxdual01"/(name+"-"+uuid4().hex)
        require(destination.resolve()==destination)
        destination.mkdir(parents=True)
        fingerprint = {p:sha((ROOT/"cx"/p).read_bytes()) for p in
                       ("co_run.py","co_run.sh",module.split(".")[-1]+".py","device.py","cool.py")}
        with (destination/"start.json").open("x") as f:
            json.dump(dict(start=time.time(),task=name,first=first,parent=os.getpid(),files=fingerprint,
                           initial=initial,ratio=ratio,timeout=timeout),f)
        print("Companion",destination.name,"native minute",first,"GPU",initial,flush=True)
        child = ROOT/".local/cxcloth"
        env = dict(os.environ,MUJOCO_GL="disable",TMPDIR=str(child),MUJOCO_LOG_FILE=str(child/"MUJOCO_LOG.TXT"),
                   CUDA_VISIBLE_DEVICES="0",CX_GPU_GUARDED="1",PYOPENGL_PLATFORM="egl",OPENBLAS_NUM_THREADS="1",
                   OMP_NUM_THREADS="1",NUMEXPR_NUM_THREADS="1",MKL_NUM_THREADS="1",PYTHONDONTWRITEBYTECODE="1")
        with (destination/"device.csv").open("x",newline="") as out:
            proc = subprocess.Popen(["taskset","-c","26","nice","-n","15",sys.executable,"-u","-B","-s",
                                    "-m",module,destination.name],env=env,cwd=ROOT,start_new_session=True,
                                    pass_fds=tuple(x.fileno() for x in locks))
            try:
                reader.bind(proc)
                limit = Limit(nv,dev,reader,ratio)
                code = device.supervise(proc,nv,dev,paths,marker,Feedback(out,reader),lanes=lanes,light=True,
                                        counters=counters,load=reader,meter=limit)
            finally:
                if proc.poll() is None:
                    thermal.notify(proc,signal.SIGKILL)
                    proc.wait(timeout=8.)
        counters.check(time.monotonic(),final=True)
        require(code==0 and native()==pid)
        with (destination/"end.json").open("x") as end:
            json.dump(dict(stop=time.time(),guard=sha((destination/"device.csv").read_bytes()),
                           result=sha((destination/"result.json").read_bytes()),cpu_ns=reader.budget.cpu_ns),end)


if __name__=="__main__":
    name, = sys.argv[1:]
    launch(name)
