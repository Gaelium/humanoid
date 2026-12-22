"""Verify an exclusive CPU action without consulting any historical native clock."""
import json
from math import isfinite
import re

from . import epoch_lease, epoch_read, isolated_join as run, thermal_epoch, twin
from .co_report import read
from .co_run import require
from .reference import sha

SEALED = {"start.json", "thermal.csv", "result.json", "stderr.log", "stdout.log"}


def clock_prefix(path, seal):
    require(path.resolve() == path and 0 < seal["bytes"] <= path.stat().st_size)
    with path.open("rb") as f:
        raw = f.read(seal["bytes"])
    require(len(raw) == seal["bytes"] and raw.endswith(b"\n") and sha(raw) == seal["sha256"]
            and raw.count(b"\n") == seal["samples"], "Clock prefix changed")
    return raw


def decode(raw):
    times = []
    records = []
    offset = None
    for line in raw.splitlines():
        t, wall, p, w, g, paused, off = map(float, line.split(b","))
        if offset is None:
            offset = wall-t
        require(0 < min(w, g) <= max(w, g) < 76 and 0 < p < 85 and paused in (0, 1)
                and isfinite(off) and off >= 0 and abs(wall-t-offset) < .1,
                "Clock or temperature out of bounds")
        times.append(t)
        records.append(dict(t=t, utc=wall, package=p, lane=w, guard=g, worker=max(w,g),
                            paused=paused, off=off))
    require(len(times) >= 2)
    thermal_epoch.coverage(times, times[0], times[-1])
    return records


def reviewed_stop(folder):
    """A missing terminal can only be reconsidered with an explicit, bound review."""
    stopped = read(folder/"stopped.json")
    details = json.loads(stopped)
    review = json.loads(read(folder/"review-stop.json"))
    require(not (folder/"end.json").exists() and not (folder/"result.json").exists() and
            review["folder"] == folder.name and review["stopped_sha256"] == sha(stopped)
            and review["reason"] and review["resume"] is True and details["error"])
    require({"start.json", "thermal.csv"} <= details["files"].keys())
    for name, digest in details["files"].items():
        require(name in (SEALED | {"observation.json", "audit.json"}))
        epoch_read.checked(folder, name, digest)
    return details


def observation(folder, start, end):
    require(re.fullmatch("series-[a-f0-9]{32}", start["session"]))
    session = run.BASE/start["session"]
    meta = json.loads(epoch_read.checked(session, "start.json", start["session_sha256"]))
    proof, owner = meta["qualification"], meta["binding"]
    cmd = run.command(proof["room"], meta["group"])
    jobs = [[n,m] for n,m in run.requested(meta["group"])]
    require(meta["registration"] == "cxthermal22" and meta["mode"] == "isolated" and
            meta["command"] == cmd and meta["names"] and meta["names"] == jobs[-len(meta["names"]):]
            and start["name"] in {n for n, _ in meta["names"]} and
            start["proof"] == proof["proof"] and owner["pid"] == start["parent"] and
            owner["locks"][run.LOCKS.index(run.SECOND)]["fd"] == start["lock_fd"]
            and meta["files"] == start["files"] and set(start["files"]) == set(run.source_names(meta["group"])))
    path = session/"clock.csv"
    epoch_read.validate_binding(owner, path, run.LOCKS, proof["boot_sha256"])
    room = epoch_read.room_folder(proof["room"])
    receipt = json.loads(epoch_read.checked(room, "review.json", proof["proof"]))
    require(receipt["qualified"] and receipt["boot_sha256"] == proof["boot_sha256"] and
            receipt["work"]["stop"] < owner["utc"] < start["start"])
    epoch_read.checked(room, "end.json", receipt["end_sha256"])
    require(start["prefix"]["bytes"] < end["clock"]["bytes"])
    raw = clock_prefix(path, end["clock"])
    prefix = raw[:start["prefix"]["bytes"]]
    require(sha(prefix) == start["prefix"]["sha256"] and prefix.endswith(b"\n")
            and prefix.count(b"\n") == start["prefix"]["samples"])
    rows = decode(raw)
    n = start["prefix"]["samples"]
    prior, work = rows[:n], rows[n:]
    require(len(work) >= 2 and 0 <= start["start"]-prior[-1]["utc"] <= 1.
            and start["start"] <= work[0]["utc"] and 0 <= end["stop"]-work[-1]["utc"] <= 1.)
    require(epoch_lease.recent(prior, prior[-1]["t"]) == start["admission"])
    return work


def measured(folder, start, end):
    require(folder.parent == twin.BASE and folder.resolve() == folder and
            re.fullmatch(re.escape(start["name"])+"-[a-f0-9]{32}", folder.name)
            and not (folder/"stopped.json").exists() and start["schedule"] == "cxthermal22"
            and start["timeout"] == run.TIMEOUT and end["status"] == 0 and set(end["files"]) == SEALED)
    for name, stamp in end["files"].items():
        epoch_read.checked(folder, name, stamp)
    rows = observation(folder, start, end)
    t = [r["t"] for r in rows]
    stats = thermal_epoch.weighted_window(rows, t, t[0], t[-1])
    elapsed = end["stop"]-start["start"]
    duty = epoch_read.transitions(folder)
    result = json.loads(read(folder/"result.json"))
    condition = run.condition(start["name"])
    require(start.get("condition") == condition)
    if condition is not None:
        from . import side_action
        side_action.verify(start["name"],result)
    require(0 < elapsed <= run.TIMEOUT+1 and result["name"] == start["name"]
            and 0 < result["cpu_s"] <= result["wall_s"] <= elapsed and
            start["start"] <= duty["first"] <= result["started"] <= end["stop"] and
            abs(result["started"]+result["wall_s"]-end["stop"]) < 2.
            and abs(duty["logged_s"]-elapsed) <= 5.7 and
            abs(stats["run_s"]-(duty["logged_s"]-duty["suspended_s"])) <= 1.,
            "Clock, worker or duty mismatch")
    return dict(folder=folder.name, name=start["name"], files=start["files"], hashes=end["files"],
                schedule="isolated-1:7", native=None, session=start["session"], clock=end["clock"]["sha256"],
                elapsed_s=elapsed, begin_utc=thermal_epoch.utc(start["start"]),
                peak_package_C=stats["peak_C"], peak_worker_C=max(r["lane"] for r in rows),
                peak_guard_C=max(r["guard"] for r in rows), p95_C=stats["p95_C"],
                max_gap_ms=1000.*max(b-a for a,b in zip(t,t[1:])), samples=len(rows),
                unsuspended_pct=100.*stats["run_s"]/elapsed), result
