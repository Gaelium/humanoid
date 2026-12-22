"""Independently authenticate a native isolation interval before using its qualification."""
import csv
from datetime import datetime
import json
import re
import sys

from . import cool, epoch_native, room_epoch
from .co_report import read
from .co_run import GPU_LOCK, JOBS, SECOND, require
from .feed import save
from .reference import ROOT, sha
from .thermal_epoch import BASE, admit_idle, boot, counters, utc

NATIVE_FILES = {"before.json", "start.json", "thermal.csv", "samples.csv"}
LOCKS = (JOBS/"cpu.lock", GPU_LOCK, SECOND)


def checked(folder, relative, digest):
    raw = read(folder/relative)
    require(sha(raw) == digest, "Changed "+relative)
    return raw


def validate_binding(lease, path, paths, epoch):
    require(lease["boot_sha256"] == epoch and lease["pid"] > 0 and lease["birth"] > 0 and
            len(lease["locks"]) == len(paths) and lease["monotonic"] > 0 and lease["utc"] > 0)
    descriptors = [*lease["locks"], lease["clock"]]
    for p, rec in zip((*paths, path), descriptors, strict=True):
        require(p == ROOT/rec["path"] and len(rec["key"]) == 3 and rec["fd"] >= 0)
    require(len(set(d["fd"] for d in descriptors)) == len(descriptors)
            and len(set(tuple(d["key"]) for d in descriptors)) == len(descriptors))


def room_folder(key):
    require(re.fullmatch("room-[0-9a-f]{32}", key))
    folder = BASE/key
    require(folder.resolve() == folder and not (folder/"stopped.json").exists())
    return folder


def headers(key):
    folder = room_folder(key)
    end = json.loads(read(folder/"end.json"))
    require(set(end["files"]) == NATIVE_FILES)
    for name, digest in end["files"].items():
        checked(folder, name, digest)
    start = json.loads(read(folder/"start.json"))
    require(start["mode"] == "isolated" and start["limit"] == end["work"]["count"] > 0 and
            start["first"] == end["work"]["first"] and start["counters"] == end["counters"] and
            start["start"] <= end["work"]["start"] < end["work"]["stop"] <= end["stop"] and
            start["command"] == [str(ROOT/".venv/bin/python"), "-B", "-s", "-m", "cx.launch",
                                 "cxrooms02", "--resume", "--panel", "full", "--limit", str(start["limit"])]
            and start["supervisor"] == ["python", "-B", "-s", "-m", "cx.epoch_native",
                                       start["trace"], str(start["limit"])])
    epoch = start["lease"]["boot_sha256"]
    validate_binding(start["lease"], folder/"samples.csv", LOCKS, epoch)
    return folder, start, end


def observed_work(folder, work):
    """Reconstruct just this invocation's after-state, even after further continuations."""
    before = json.loads(read(folder/"before.json"))
    latest = room_epoch.ledger()
    after = dict(latest, pending=before["pending"][work["count"]:])
    add = before["pending"][:work["count"]]
    names = dict(launches=[work["launch"]], starts=[p+"-"+work["launch"] for p in add], completed=add)
    for k in names:
        after[k] = {p: latest[k][p] for p in [*before[k], *names[k]]}
    require(room_epoch.verify(before, after, work["count"]) == work)
    for name in add:
        # A prior interruption may leave a start with no result. The new
        # execution must answer precisely the preserved request.
        request = room_epoch.load(room_epoch.ROOMS/"completed"/(name+".json"))["request"]
        for key in before["starts"]:
            if key.startswith(name+"-") and re.fullmatch("[a-f0-9]{32}", key[len(name)+1:]):
                prior = room_epoch.load(room_epoch.ROOMS/"starts"/(key+".json"))
                require(request == prior["request"], "Interrupted request changed")


def transitions(folder):
    """Logged transitions are suitable for duty, never for an unweighted temperature p95."""
    with (folder/"thermal.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    first = datetime.fromisoformat(rows[0]["utc"]).timestamp()-float(rows[0]["elapsed_s"])
    peak, prev, rest = 0., 0., 0.
    previous = "run"
    for r in rows:
        t = float(r["elapsed_s"])
        dt = t-prev
        paused = float(r["rest_s"])
        require(0 <= dt <= 5.5 and r["state"] in ("run", "rest") and
                abs(datetime.fromisoformat(r["utc"]).timestamp()-first-t) <= .25 and
                abs(paused-rest-dt*(previous == "rest")) < .005 and
                0 < float(r["sample_C"]) <= float(r["peak_C"]) < 85 and
                peak <= float(r["peak_C"]), "Invalid guard transition")
        peak, prev, rest, previous = float(r["peak_C"]), t, paused, r["state"]
    return dict(first=first, last=first+prev, logged_s=prev, suspended_s=rest,
                peak_C=peak, unsuspended_pct=100*(prev-rest)/prev)


def verify(key):
    folder, start, end = headers(key)
    observed_work(folder, end["work"])
    trace = transitions(folder)
    require(trace["first"] <= end["work"]["start"] and
            trace["last"] <= end["stop"]+.25 and end["stop"]-trace["last"] < 6.)
    summary = epoch_native.exposure(folder, end["work"])
    require(summary == end["summary"] and summary["full"]["peak_C"] <= trace["peak_C"]+1.)
    return dict(batch="cxthermal22", mode="native", guard=key, work=end["work"],
                end_sha256=sha(read(folder/"end.json")), idle_sha256=start["idle"],
                boot_sha256=start["lease"]["boot_sha256"], transitions=trace, **summary)


def admit(key):
    """Fast repeat check including the sealed clock, current boot, counters and pilot."""
    folder, start, end = headers(key)
    receipt = json.loads(read(folder/"review.json"))
    require(receipt["end_sha256"] == sha(read(folder/"end.json")) and receipt["guard"] == key and
            receipt["boot_sha256"] == start["lease"]["boot_sha256"] == boot() and
            receipt["work"] == end["work"] and receipt["qualified"] and end["summary"]["qualified"]
            and end["summary"]["complete_minutes"] >= 30 and not end["summary"]["failed_minutes"])
    baseline = admit_idle(start["trace"])
    require(start["idle"] == baseline["sha256"] and baseline["last_counters"] == end["counters"]
            and epoch_native.check_pilot(baseline,room=key) == start["pilot"] and counters()[1] == end["counters"])
    return dict(room=key, boot_sha256=boot(), counters=end["counters"],
                proof=sha(read(folder/"review.json")), trace=start["trace"])


def audit(key):
    result = verify(key)
    folder = room_folder(key)
    if (folder/"review.json").exists():
        require(json.loads(read(folder/"review.json")) == result)
    else:
        save(folder/"review.json", result)
    view = {k:v for k, v in result.items() if k not in ("minutes", "final_five", "boot_sha256")}
    view["begin_utc"] = utc(result["work"]["start"])
    view["end_utc"] = utc(result["work"]["stop"])
    print(json.dumps(view, indent=2, sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    args = sys.argv[1:]
    if len(args) == 1:
        room_folder(args[0])
        cool.MODULES += ("cx.epoch_read",)
        sys.argv[1:] = ["--light", "cx.epoch_read", "audit", args[0]]
        cool.main()
    else:
        op, name = args
        require(op == "audit")
        audit(name)
