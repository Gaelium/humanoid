"""The GPU lane of the queue: one job at a time, watched, beside the CPU workers.

    python -m simq submit --gpu [MIB] ...            MIB of free VRAM the job needs at its start, at least 3328
    python -m simq gpu [--until-empty] [--cpus 26,28]     the lane itself: its own process, started by the lead

The rules and their numbers are those of cx/GPU.md, and the code that reads and judges the board is imported from
cx/device.py (read, guard and the limits) and cx/cool.py (watched). A job starts only on a cool board (70 C or less) with
enough free VRAM, no other compute process and no project GPU lock held in either owner checkout. Until then it stays queued
and "simq status BATCH" says why. A running job ends at 85 C, below 1332 MiB free, when another compute process or lock
appears, when the monitor misses a second, or at its timeout. While the CPU package is at hold_c of machine.json (90 C) or
more, the processes of the job are stopped, until it is 5 C cooler; that time doesn't count towards the timeout, and 120 s of it
in one go end the job. The memory limit and the memory floor of the CPU jobs hold here too, and both sides count each other's jobs
(simq/memory.py). Every result line carries "gpu": peak temperature, least free VRAM, seconds stopped and what ended the job, if a
limit did; the samples are in gpu.csv in the folder of the job.

The interpreter belongs to an owner checkout. It runs with -B and PYTHONDONTWRITEBYTECODE, and HOME and every cache point
to work/gpu, so nothing is written there. Its locks are looked up in /proc/locks and never opened.
A job gets a new process each time, under Python 3.12 with MuJoCo 4.1.0 and Warp, NOT the MuJoCo 3.3.7 of the CPU jobs.
"""
import contextlib
import csv
import fcntl
import hashlib
import json
import os
from pathlib import Path
import pwd
import select
import signal
import sys
import threading
import time
import types

from . import memory, store
from .worker import Child, ending, package_c

# From the home folder that the system has on record, not from $HOME, which a job of the lane gets anew, and not from the place of this file, which may be a worktree or
# an exported copy: two lanes that look for the lock in different folders would both start.
ROBOTICS = Path(pwd.getpwuid(os.getuid()).pw_dir, "Desktop/robotics")
HOME = ROBOTICS / "claude/work/gpu"         # one per machine, whatever SIMQ_HOME is
OWNER = ROBOTICS / "humanoid/.local"
LOCKS = [folder / name for folder in (OWNER, OWNER / "fable", HOME.parents[1] / "humanoid/.local", HOME.parents[1] / "humanoid/.local/fable")
         for name in ("accelerator.lock", "gpu.lock", "cuda.lock")]
CPUS = (26, 28)             # monitor, job. cx/GPU.md: on one shared CPU the monitor once missed a second
EVERY = .1                  # s between samples
GAP = 1.                    # s without a sample that end the job
REST = 120.                 # s of rest in one go that end it


def python():
    return str(OWNER / "gpu/bin/python")


def environment(cwd):
    """The queue's environment with HOME and every cache under work/gpu."""
    env = store.environment(cwd)
    for key, sub in dict(HOME="home", TMPDIR="tmp", XDG_CACHE_HOME="cache", XDG_DATA_HOME="share", XDG_STATE_HOME="state",
                         MPLCONFIGDIR="cache/matplotlib", WARP_CACHE_PATH="cache/warp", CUDA_CACHE_PATH="cache/cuda",
                         NUMBA_CACHE_DIR="cache/numba", __GL_SHADER_DISK_CACHE_PATH="cache/nv-shader").items():
        (HOME / sub).mkdir(parents=True, exist_ok=True)
        env[key] = str(HOME / sub)
    env.update(PYTHONDONTWRITEBYTECODE="1", CUDA_VISIBLE_DEVICES="0", CUDA_CACHE_MAXSIZE="536870912", NUMEXPR_NUM_THREADS="1",
               PYOPENGL_PLATFORM="egl", __EGL_VENDOR_LIBRARY_FILENAMES="/usr/share/glvnd/egl_vendor.d/10_nvidia.json")
    env.pop("LIBGL_ALWAYS_SOFTWARE", None)
    return env


def held(paths=LOCKS):
    """Is one of these lock files locked by anyone? Read from /proc/locks, so the files are never opened."""
    keys = set()
    for path in paths:
        if path.is_file() and not path.is_symlink():
            s = path.stat()
            keys.add((os.major(s.st_dev), os.minor(s.st_dev), s.st_ino))
    for line in Path("/proc/locks").read_text().splitlines():
        major, minor, inode = line.replace("-> ", "").split()[5].split(":")
        if (int(major, 16), int(minor, 16), int(inode)) in keys:
            return True
    return False


class Board:
    """NVML through the pinned pynvml.py of the GPU interpreter, run from its text so that no bytecode is written."""

    def __init__(self):
        from robot.egl_guard import NVML_SHA
        path = OWNER / "gpu/lib/python3.12/site-packages/pynvml.py"
        text = path.read_bytes()
        if hashlib.sha256(text).hexdigest() != NVML_SHA:
            raise RuntimeError(f"{path} is not the pinned file")
        self.nv = sys.modules["pynvml"] = types.ModuleType("pynvml")
        exec(compile(text, str(path), "exec"), self.nv.__dict__)
        self.nv.nvmlInit()
        if self.nv.nvmlDeviceGetCount() != 1:
            raise RuntimeError("Expected one GPU")
        self.dev = self.nv.nvmlDeviceGetHandleByIndex(0)

    def read(self, pid=None):
        from cx import device
        r = device.read(self.nv, self.dev, pid, rendering=True)
        r["locked"] = int(held())       # cx.device looks beside its own checkout, which is not where the locks are now
        r["cpu"] = package_c() or 0.
        return r

    def close(self):
        self.nv.nvmlShutdown()


def ready(r, need, hold_c=90.):
    """Why a job that needs so many MiB cannot start now, or None."""
    from cx import device
    try:
        device.guard(r, initial=True)
    except RuntimeError as error:
        return f"{error} ({r['temp']} C, {r['free']} MiB free, {r['foreign']} other compute processes, lock held: {bool(r['locked'])})"
    if r["free"] < need:
        return f"{r['free']} MiB free, the job needs {need}"
    if r["cpu"] >= hold_c:
        return f"CPU package at {r['cpu']:.0f} C"
    return None


class Watch:
    """Samples of one job, its limits and the summary for the result line."""

    def __init__(self, folder, hold_c=90.):
        self.t0 = self.last = time.monotonic()
        self.n, self.why = 0, None
        self.hold, self.cpu, self.since, self.rested = hold_c, 0., None, 0.        # since: when the present rest began
        self.peak = dict(peak_gpu_c=0, least_free_mib=10**6, peak_job_mib=0., peak_util=0, peak_w=0., peak_package_c=0., longest_gap_s=0.)
        folder.mkdir(parents=True, exist_ok=True)
        self.file = open(folder / "gpu.csv", "w", newline="")
        self.csv = csv.writer(self.file)
        self.csv.writerow("s gpu_c free_mib job_mib util power_w package_c".split())

    def sample(self, read, pid, now=time.monotonic):
        """-> None, or why the job must end."""
        from cx import device
        try:
            r = read(pid)
        except Exception as error:
            self.why = f"monitor failed: {error!r}"
            return self.why
        t = now()
        gap, self.last = t - self.last, t
        p, self.n, self.cpu = self.peak, self.n + 1, r["cpu"]
        for key, value in (("peak_gpu_c", r["temp"]), ("peak_job_mib", r["worker"]), ("peak_util", r["util"]), ("peak_w", r["power"]),
                           ("peak_package_c", r["cpu"]), ("longest_gap_s", round(gap, 3))):
            p[key] = max(p[key], value)
        p["least_free_mib"] = min(p["least_free_mib"], r["free"])
        self.csv.writerow([round(t - self.t0, 2), r["temp"], r["free"], r["worker"], r["util"], r["power"], r["cpu"]])
        try:
            device.guard(r)
        except RuntimeError as error:
            self.why = f"{error} ({r['temp']} C, {r['free']} MiB free, {r['foreign']} other compute processes, lock held: {bool(r['locked'])})"
        if gap > GAP:
            self.why = f"monitor missed {gap:.2f} s"
        return self.why

    def rest(self, group):
        """Stop the processes of the job on a hot CPU package. The CUDA work already sent still finishes."""
        if self.since is None and self.cpu >= self.hold:
            os.killpg(group, signal.SIGSTOP)
            self.since = self.last
        elif self.since is not None and self.cpu <= self.hold - 5:
            os.killpg(group, signal.SIGCONT)
            self.rested, self.since = self.resting(), None
        elif self.since is not None and self.last - self.since > REST:
            self.why = f"CPU package at {self.cpu:.0f} C after {REST:.0f} s of rest"
        return self.why

    def resting(self):
        return self.rested + (0. if self.since is None else self.last - self.since)

    def close(self):
        self.file.close()
        return dict(self.peak, stopped_s=round(self.resting(), 2), samples=self.n, seconds=round(self.last - self.t0, 2), stopped_by=self.why)


def answer(child, watch, read, deadline, stop, ram):
    """The two lines of a child, sampling the board all the while. -> body dictionary, or why there is none."""
    lines = []
    while len(lines) < 2:
        why = watch.sample(read, child.p.pid) or watch.rest(child.p.pid)
        if why:
            return f"GPU limit: {why}"
        if why := ram.due():
            return why
        if stop.is_set():
            return "stopped"
        if time.time() > deadline + watch.resting():
            return "timeout"
        if select.select([child.fd], [], [], EVERY)[0]:
            data = os.read(child.fd, 1 << 20)
            if not data:
                return "died"
            child.buf += data
            *ready_lines, child.buf = child.buf.split(b"\n")
            lines += ready_lines
    return json.loads(lines[1])


def say(state, **more):
    path = store.HOME / "gpu.json"
    tmp = path.with_suffix(".part")
    tmp.write_text(json.dumps(dict(state=state, at=time.strftime("%Y-%m-%d %H:%M:%S"), pid=os.getpid(), **more)))
    tmp.rename(path)


def state():
    """What the lane of this SIMQ_HOME last said, for simq status."""
    try:
        z = json.loads((store.HOME / "gpu.json").read_text())
        os.kill(z["pid"], 0)
        return z
    except (OSError, ValueError):
        return dict(state="not running, the lead starts it with python -m simq gpu")


@contextlib.contextmanager
def alone():
    """One lane per machine, whatever its SIMQ_HOME."""
    HOME.mkdir(parents=True, exist_ok=True)
    with open(HOME / "lane.lock", "a") as fd:
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("Another GPU lane is running on this machine")
        yield


def job(db, row, who, conf, cpu, read, log, stop):
    """Run one claimed job in a new process and write its result line."""
    from cx.cool import watched
    sha, key = row["commit_sha"], store.HOME / "runs" / row["batch"] / row["key"]
    t0, start, watch, child, ram, stats, body = time.time(), os.path.getsize(log.name), None, None, None, {}, "stopped"
    try:
        cwd = store.export(sha)
        command = ["/usr/bin/taskset", "-c", str(cpu), "/usr/bin/nice", "-n", "15", python(), "-u", "-B", "-s"]
        watch = Watch(key, conf.get("hold_c", 90))
        child = Child(sha, None, log, command=command, env=environment(cwd), wrap=watched)      # ends with this process
        store.runs_in(db, row, child.p.pid)
        ram = memory.Watch(child.p.pid, store.limit(row))
        child.p.stdin.write(json.dumps(dict(id=row["id"], entry=row["entry"], params=json.loads(row["params"]), out=str(key))) + "\n")
        child.p.stdin.flush()
        body = answer(child, watch, read, t0 + row["timeout"], stop, ram)
    except Exception as error:
        body = f"lane failure: {error!r}"
    finally:
        if isinstance(body, dict):
            ram.last()
            child.close()
        else:
            body = ending(child, body, stop, log, start)
        if watch:
            stats = watch.close()
    if body == "stopped":
        db.execute("update jobs set status='queued-gpu' where id=?", (row["id"],))
        return
    wall, peak = round(time.time() - t0, 2), ram and ram.peak
    if isinstance(body, dict):
        store.finish(db, row, who, 0, body.pop("status"), wall, dict(body, gpu=stats), peak)
    else:
        store.finish(db, row, who, 0, "timeout" if body == "timeout" else "error", wall, dict(record=None, error=str(body), gpu=stats), peak)


def run(until_empty=False, cpus=None):
    conf = store.machine()
    who = conf["name"] + store.GPU
    monitor, cpu = cpus or conf.get("gpu_cpus") or CPUS
    with store.lock("gpu.lock"), alone():
        memory.yield_first()
        os.sched_setaffinity(0, {monitor})
        db, board = store.connect(), Board()
        db.execute("update jobs set status='queued-gpu' where status='running' and machine=?", (who,))
        stop = threading.Event()
        for s in (signal.SIGTERM, signal.SIGINT):
            signal.signal(s, lambda *_: stop.set())
        (store.HOME / "logs").mkdir(exist_ok=True)
        print(f"simq: GPU lane of {conf['name']}, monitor on CPU {monitor}, job on CPU {cpu}, home {store.HOME}", flush=True)
        try:
            with open(store.HOME / "logs/gpu.log", "a") as log:
                while not stop.is_set():
                    need = store.next_gpu(db)
                    if need is None:
                        if until_empty:
                            break
                        say("idle")
                        stop.wait(2)
                        continue
                    why, row = ready(board.read(), need, conf.get("hold_c", 90)), None
                    if not why:
                        try:
                            row = store.claim(db, conf["name"], 0, gpu=True, floor=conf.get("mem_floor_mib", memory.FLOOR))
                        except memory.Short as short:
                            why = str(short)
                    if row is None:
                        say("waiting", why=why or "an exclusive CPU job is running, or this job must run alone")
                        stop.wait(2)
                        continue
                    say("running", batch=row["batch"], key=row["key"])
                    job(db, row, who, conf, cpu, board.read, log, stop)
        finally:
            board.close()
            (store.HOME / "gpu.json").unlink(missing_ok=True)


if __name__ == "__main__":
    sys.exit("Use python -m simq gpu")
