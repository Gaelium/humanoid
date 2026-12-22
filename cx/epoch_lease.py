"""A new lease is bound to a live process and a particular open clock file."""
from math import isfinite
import os
from pathlib import Path
import time

from .co_run import JOBS, birth, direct, require
from .reference import ROOT
from .thermal_epoch import boot, coverage, quiet_minute, weighted_window


def identity(path):
    require(path.is_absolute() and path.resolve() == path and path.is_file(), "Missing or redirected clock")
    st = path.stat()
    return [os.major(st.st_dev), os.minor(st.st_dev), st.st_ino]


def opened(fd, path, pid):
    ref = Path("/proc")/str(pid)/"fd"/str(fd)
    require(os.readlink(ref) == str(path) and os.path.samestat(ref.stat(), path.stat()),
            "Replaced supervisor descriptor")


def bind(locks, stream):
    """Called only by the owner after acquiring all leases and opening a unique log."""
    pid = os.getpid()
    owner = Path("/proc")/str(pid)
    def record(f):
        path = Path(f.name)
        return dict(path=str(path.relative_to(ROOT)), key=identity(path), fd=f.fileno())
    return dict(pid=pid, birth=birth(owner), boot_sha256=boot(), locks=[record(f) for f in locks],
                clock=record(stream), monotonic=time.monotonic(), utc=time.time())


def check(info, cmd, lane, nice, expected_locks, clock, *, parent=None):
    """Use the expected command and files from the study, never from a self-asserted record."""
    pid = info["pid"]
    require(isinstance(pid, int) and pid > 0 and (parent is None or pid == parent))
    owner = Path("/proc")/str(pid)
    require(boot() == info["boot_sha256"] and birth(owner) == info["birth"]
            and (owner/"cwd").resolve() == ROOT and os.sched_getaffinity(pid) == {lane}
            and os.getpriority(os.PRIO_PROCESS, pid) == nice, "Changed boot or supervisor")
    args = (owner/"cmdline").read_bytes().split(b"\0")
    require(args == [os.fsencode(v) for v in cmd]+[b""], "Unexpected supervisor command")
    require(len(expected_locks) == len(info["locks"]) and JOBS/"cpu.lock" in expected_locks)
    for path, rec in zip(expected_locks, info["locks"], strict=True):
        require(ROOT/rec["path"] == path and rec["key"] == identity(path))
        opened(rec["fd"], path, pid)
        direct((owner/"fdinfo"/str(rec["fd"])).read_text(), tuple(rec["key"]), pid)
    log = info["clock"]
    require(ROOT/log["path"] == clock and identity(clock) == log["key"], "Wrong observation clock")
    opened(log["fd"], clock, pid)
    require(birth(owner) == info["birth"] and
            abs(time.time()-info["utc"]-time.monotonic()+info["monotonic"]) <= .25,
            "Discontinuous supervisor clock")
    return pid


def recent(rows, end):
    """Require five full elapsed minutes immediately preceding entry on one clock."""
    times = [r["t"] for r in rows]
    require(len(times) >= 2 and times[0] <= end-300 and times[-1] >= end)
    coverage(times, times[0], times[-1])
    require(all(0 < r["package"] < 85 and 0 < r["worker"] < 76 and r["paused"] in (0, 1)
                and isfinite(r["off"]) and r["off"] >= 0 for r in rows))
    windows = [weighted_window(rows, times, end-60*i, end-60*(i-1)) for i in range(5, 0, -1)]
    require(all(map(quiet_minute, windows)), "Require five consecutive cool minutes")
    return windows


def aligned(rows, begin, end):
    """Require bracketing coverage for both the exposure and its entire matched prior."""
    require(isfinite(begin) and isfinite(end) and end > begin)
    t = [r["t"] for r in rows]
    margin = begin-(end-begin)
    require(len(t) > 1 and t[0] <= margin < begin < end <= t[-1], "Insufficient time-matched evidence")
    coverage(t, t[0], t[-1])
    def duty(a, b):
        r = weighted_window(rows, t, a, b)
        return dict(unsuspended_pct=100.*r["run_s"]/(b-a), peak_logged_C=r["peak_C"], samples=r["samples"])
    prior, overlap = duty(margin, begin), duty(begin, end)
    return dict(prior=prior, overlap=overlap,
                change_pp=overlap["unsuspended_pct"]-prior["unsuspended_pct"])
