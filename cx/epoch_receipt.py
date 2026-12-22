"""Read-only reconstruction of the first postboot interruption. Never grants admission."""
from datetime import datetime
import json

from . import epoch_native, epoch_pilot, epoch_read, room_epoch as rooms, thermal_epoch as heat
from .co_report import read
from .co_run import require
from .reference import sha

FOLDER = heat.BASE/"room-f6f20d588de044389a3fe4ce9d3fdf0f"
LAUNCH = "c0c2de9a3e4f444899817cb2e6f6c95d"
RECHECK = "619339dc7cc84330bb95f7647616f2e9.jsonl"


def interrupted(before, current, launch):
    """Count only successes from this launch, even when the queue is later resumed."""
    for key in ("launches", "starts", "completed"):
        rooms.unchanged(before, current, key)
    require(launch in current["launches"] and launch not in before["launches"])
    plan = rooms.load(rooms.ROOMS/"launches"/(launch+".json"))
    jobs = plan["jobs"]
    require(jobs == before["pending"][:14] and len(jobs) == plan["limit"] == 14 and
            plan["workers"] == 1 and plan["affinity"] == [28])
    starts = {p for p in current["starts"] if p.endswith("-"+launch)}
    require(starts == {k+"-"+launch for k in jobs[:12]})
    completed = {}
    for k in jobs:
        if k not in current["completed"]:
            continue
        row = rooms.load(rooms.ROOMS/"completed"/(k+".json"))
        if row["execution"] != launch:
            continue
        req = rooms.load(rooms.ROOMS/"starts"/(k+"-"+launch+".json"))
        require(row["job"] == k and row["request"] == req["request"] and row["rows"] and
                not row["human_interventions"] and "error" not in row and row["cpu_s"] > 0)
        completed[k] = current["completed"][k]
    missing = jobs[11]
    require(list(completed) == jobs[:11] and missing == "D-7335852022955743-item")
    path = rooms.ROOMS/"starts"/(missing+"-"+launch+".json")
    attempt = rooms.load(path)
    require(attempt["request"]["case"]["task"] == "mug" and attempt["request"]["variant"] == "D")
    return dict(launch=launch, planned=14, completed=len(completed), interrupted=missing,
                started_utc=attempt["utc"], start_sha256=sha(read(path)),
                results_sha256=rooms.fingerprint(completed), before=len(before["completed"]),
                after=len(before["completed"])+len(completed))


def summary(screen):
    return {k:screen[k] for k in ("begin_utc", "end_utc", "samples", "peak_C", "changes",
                                  "observer_cpu_pct", "screened", "sha256", "max_gap_s")}


def stopped():
    raw = read(FOLDER/"stopped.json")
    stop = json.loads(raw)
    require(stop["error"] == "End isolation test for thermal review" and
            not (FOLDER/"end.json").exists() and not (FOLDER/"review.json").exists() and
            set(stop["files"]) == epoch_read.NATIVE_FILES)
    for name, digest in stop["files"].items():
        epoch_read.checked(FOLDER, name, digest)
    before = rooms.load(FOLDER/"before.json")
    start = rooms.load(FOLDER/"start.json")
    require(start["mode"] == "isolated" and start["limit"] == 14 and
            start["first"] == before["pending"][0] and len(before["completed"]) == 161)
    boot = start["lease"]["boot_sha256"]
    epoch_read.validate_binding(start["lease"], FOLDER/"samples.csv", epoch_read.LOCKS, boot)
    idle = dict(heat.idle(start["trace"]), boot_sha256=boot)
    require(idle["screened"] and idle["sha256"] == start["idle"] and
            boot != (heat.INCIDENT/"boot-before.sha256").read_text().strip() and
            epoch_native.check_pilot(idle) == start["pilot"])
    pilot, = heat.BASE.glob("pilot-*/end.json")
    meta = rooms.load(pilot.parent/"start.json")
    proof = rooms.load(pilot)
    witness = proof["proof"]
    require(meta["command"] == epoch_pilot.COMMAND and meta["idle"] == idle and
            idle["last_counters"] == proof["counters"] == start["counters"] and
            idle["end"] < witness["work"]["start"] < witness["work"]["stop"] < start["start"])
    epoch_read.observed_work(pilot.parent, witness["work"])
    progress = interrupted(before, rooms.ledger(), LAUNCH)
    log = epoch_read.transitions(FOLDER)
    rows = epoch_native.samples(FOLDER/"samples.csv")
    last = rows[-1]
    end = datetime.fromisoformat(stop["utc"]).timestamp()
    exposure = heat.sustained(rows, rows[0]["t"], last["t"], work=False)
    require(0 <= rows[0]["t"]-start["start"] < 1 and 0 <= end-last["t"] < 1 and
            0 <= last["t"]-log["last"] < 1 and last["paused"] and
            last["package"] == exposure["full"]["peak_C"] >= 85 and not exposure["qualified"] and
            start["start"] < datetime.fromisoformat(progress["started_utc"]).timestamp() < end)
    after = heat.idle(RECHECK)
    header = json.loads(read(heat.JOBS/"heat"/RECHECK).splitlines()[0])
    require(0 < after["start"]-end < 60 and idle["cores"] == after["cores"] and
            header["throttle"].keys() == start["counters"].keys())
    changes = {k:v-start["counters"][k] for k,v in header["throttle"].items() if v != start["counters"][k]}
    require(changes == {"8":9, "12":2, "28":1})
    return dict(batch="cxthermal22", idle=summary(idle), recheck=summary(after),
                pilot=dict(peak_C=witness["peak_C"], worker_C=witness["worker_C"],
                           elapsed_s=witness["elapsed_s"], receipt_sha256=start["pilot"],
                           completed=witness["work"]["first"]), rooms=progress,
                native=dict(qualified=False, reason=stop["error"], end_utc=stop["utc"],
                            stop_sha256=sha(raw), samples_sha256=stop["files"]["samples.csv"],
                            guard_seconds=exposure["seconds"], last_transition_peak_C=log["peak_C"],
                            transition_rest_s=log["suspended_s"], last_worker_C=last["worker"],
                            paused_at_stop=True, full=exposure["full"]),
                physical_deltas_to_recheck_start=changes, gpu_qualified=False, concurrent_work=False)


if __name__ == "__main__":
    print(json.dumps(stopped(), indent=2, sort_keys=True, allow_nan=False))
