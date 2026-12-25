"""Memory of the queue: a job may fail, but it must never crowd out the programs of the person whose laptop this is.

On 25 December 2026 four hung jobs of 5 to 8 GB filled the machine, and the kernel closed a window of VS Code and three browser processes
before it took one of the jobs. Since then
  yield_first  everything the queue starts offers itself to the kernel before anything else,
  Watch        a job that passes the limit of its batch is stopped, together with everything it started,
  Floor        no job starts while the machine itself is short of memory.
Linux only: all of it reads /proc. Sizes are MiB.
"""
import contextlib
import json
import os
from pathlib import Path
import signal
import threading
import time

ADJ = 900           # oom_score_adj. VS Code gives its windows 300 and Firefox its tabs 233; raising one's own needs no rights
LIMIT = 3072        # of a job whose batch names none. Peaks on 25 December 2026: score.run 1366 in a new process and 1556 in one that had run many jobs, other
                    # scored lists 1019, bodies.trial 532, arm lists 120 to 240. Four such jobs at the limit take 12 of the 32 GB
MOST = 8192         # that a batch may ask for
FLOOR = 6144        # available on the machine, or no job starts; "mem_floor_mib" of machine.json
ROOM = 512          # above the floor again before a wait ends, so that it does not begin anew with the next job
EVERY = .25         # s between two looks at a job. A job can fill 1 to 2 GB in a second


def yield_first():
    """This process, and everything it starts from now on, goes before the programs of the user when memory runs out."""
    path = Path("/proc/self/oom_score_adj")
    with contextlib.suppress(OSError):
        if int(path.read_text()) < ADJ:
            path.write_text(str(ADJ))


def available():
    for line in Path("/proc/meminfo").read_text().splitlines():
        if line.startswith("MemAvailable:"):
            return int(line.split()[1]) // 1024


def tree(pid):
    """The process and all its descendants. Orphans stay in it, because child.py adopts them."""
    out, todo = [], [pid]
    while todo:
        out.append(todo.pop())
        with contextlib.suppress(OSError):          # it may end while we look
            for thread in os.listdir(f"/proc/{out[-1]}/task"):
                todo += map(int, Path(f"/proc/{out[-1]}/task/{thread}/children").read_text().split())
    return out


def used(pids, shared=False):
    """RAM and swap of these processes. Pages that forks share count for each of them, or by share, which is exact and slower."""
    total = 0
    for pid in pids:
        with contextlib.suppress(OSError):
            for line in Path(f"/proc/{pid}/{'smaps_rollup' if shared else 'status'}").read_text().splitlines():
                if line.startswith(("Pss:", "SwapPss:") if shared else ("VmRSS:", "VmSwap:")):
                    total += int(line.split()[1])
    return total // 1024


def stop(pid):
    """End a job by number: ``pid``, its process group, and whatever it started that left the group."""
    for p in tree(pid)[1:]:
        with contextlib.suppress(ProcessLookupError):
            if os.getpgid(p) != pid:
                os.kill(p, signal.SIGKILL)
    with contextlib.suppress(ProcessLookupError):
        os.killpg(pid, signal.SIGKILL)


class Watch:
    """The memory of one job, looked at from the loop that waits for its answer. It includes what earlier jobs left in the process, at most a
    third of the limit (worker.slot). A spike shorter than EVERY is missed by the limit, but the peak has it if it was in the job's own process."""

    def __init__(self, pid, limit):
        self.pid, self.limit, self.peak, self.next = pid, limit, 0, 0.
        with contextlib.suppress(OSError):          # the kernel's own peak of this process, VmHWM, begins anew
            Path(f"/proc/{pid}/clear_refs").write_text("5")

    def look(self):
        """-> None, or why the job must end."""
        pids = tree(self.pid)
        mib = used(pids)
        if mib > self.limit:
            mib = used(pids, shared=True)
        self.peak = max(self.peak, mib)
        if mib > self.limit:
            return (f"memory limit: the job had {self.peak} MiB at its peak in {len(pids)} process{'es' * (len(pids) > 1)}, and its limit is {self.limit} MiB "
                    "(python -m simq submit --mem MIB)")

    def due(self):
        if time.monotonic() >= self.next:
            self.next = time.monotonic() + EVERY
            return self.look()

    def last(self):
        """The peak of a job that has just answered."""
        with contextlib.suppress(OSError):
            for line in Path(f"/proc/{self.pid}/status").read_text().splitlines():
                if line.startswith("VmHWM:"):
                    self.peak = max(self.peak, int(line.split()[1]) // 1024)
        return self.peak


def short(floor):
    """Why no job may start now, or None."""
    mib = available()
    if mib < floor:
        return f"{mib} MiB of memory available on this machine, no job starts below {floor} MiB"


class Floor:
    """Shared by the workers of one queue. Says once when a wait begins and when it ends, and keeps the reason in memory.json for simq status."""

    def __init__(self, home, floor):
        self.file, self.floor, self.waiting, self.lock = Path(home) / "memory.json", floor, False, threading.Lock()
        self.close()

    def low(self):
        with self.lock:
            why, now = short(self.floor + ROOM * self.waiting), time.strftime("%Y-%m-%d %H:%M:%S")
            if why and not self.waiting:
                print(f"simq: {now}, waiting: {why}", flush=True)
                tmp = self.file.with_suffix(".part")
                tmp.write_text(json.dumps(dict(why=why, since=now, pid=os.getpid())))
                tmp.rename(self.file)
            elif self.waiting and not why:
                print(f"simq: {now}, jobs start again", flush=True)
                self.close()
            self.waiting = bool(why)
            return self.waiting

    def close(self):
        self.file.unlink(missing_ok=True)


def waiting(home):
    """What the queue of this SIMQ_HOME last said about its floor, or None."""
    try:
        z = json.loads((Path(home) / "memory.json").read_text())
        os.kill(z.pop("pid"), 0)
        return z
    except (OSError, ValueError):
        return None
