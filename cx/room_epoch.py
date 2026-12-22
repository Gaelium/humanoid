"""Check the interrupted room request and every subsequent bounded, isolated launch."""
from datetime import datetime
import json
from pathlib import Path
import re
import sys

from .co_run import require
from .reference import ROOT, sha
from .restart_audit import ROOMS, LAUNCH, fingerprint, load, prefix, read


def ledger():
    original = load(ROOT/"cx/results/cxthermal21_stop.json")["rooms"]
    require(prefix() == original, "Changed pre-reboot room evidence")
    queue = load(ROOMS/"launches"/(LAUNCH+".json"))["jobs"][110:]
    require(fingerprint(queue) == original["pending_order_sha256"])
    completed = {p.stem: sha(read(p)) for p in (ROOMS/"completed").glob("*.json")}
    n = len(completed)-original["saved_at_stop"]
    require(0 <= n <= len(queue) and set(queue) & completed.keys() == set(queue[:n]),
            "The frozen room order was not preserved")
    launches = {p.stem: sha(read(p)) for p in (ROOMS/"launches").glob("*.json")}
    starts = {p.stem: sha(read(p)) for p in (ROOMS/"starts").glob("*.json")}
    return dict(completed=completed, starts=starts, launches=launches, pending=queue[n:],
                source=original["source"], manifest=original["manifest_sha256"])


def unchanged(before, after, key):
    require(before[key].items() <= after[key].items(), "Changed prior "+key)
    return after[key].keys()-before[key].keys()


def verify(before, after, limit):
    """The result times delimit real work. No setup, post-run idle or prior attempts."""
    require(0 < limit <= len(before["pending"]) and before["source"] == after["source"]
            and before["manifest"] == after["manifest"])
    planned = before["pending"][:limit]
    require(after["pending"] == before["pending"][limit:])
    launches = unchanged(before, after, "launches")
    require(len(launches) == 1, "Expected a fresh launch UUID")
    launch, = launches
    require(launch != LAUNCH and re.fullmatch("[a-f0-9]{32}", launch))
    info = load(ROOMS/"launches"/(launch+".json"))
    require(info["limit"] == limit and info["workers"] == 1 and info["affinity"] == [28]
            and info["jobs"] == planned, "Unexpected request, worker count or affinity")
    require(unchanged(before, after, "completed") == set(planned)
            and unchanged(before, after, "starts") == {k+"-"+launch for k in planned})
    cpu = wall = 0.
    times = []
    for key in planned:
        row = load(ROOMS/"completed"/(key+".json"))
        start = load(ROOMS/"starts"/(key+"-"+launch+".json"))
        require(row["request"] == start["request"] and row["job"] == key
                and row["execution"] == launch and row["human_interventions"] == 0
                and "error" not in row and row["rows"] and 0 < row["cpu_s"] <= row["wall_s"]+.01,
                "Incomplete or mismatched request")
        if key == "J-5902727713605902-same":
            old = load(ROOMS/"starts"/(key+"-"+LAUNCH+".json"))
            require(old["request"] == row["request"], "The interrupted sink request changed")
        a, b = (datetime.fromisoformat(row[k]).timestamp() for k in ("started", "finished"))
        require(a < b and abs(b-a-row["wall_s"]) < .25 and
                (not times or 0 <= a-times[-1][1] <= 1.), "Interrupted or overlapping work")
        times.append((a, b))
        cpu += row["cpu_s"]
        wall += row["wall_s"]
    return dict(launch=launch, first=planned[0], last=planned[-1], count=limit,
                before=len(before["completed"]), after=len(after["completed"]),
                prior_results_sha256=fingerprint(before["completed"]),
                results_sha256=fingerprint({k: after["completed"][k] for k in planned}),
                start=times[0][0], stop=times[-1][1], cpu_s=cpu, wall_s=wall,
                frozen_revision=after["source"]["revision"], manifest_sha256=after["manifest"])


if __name__ == "__main__":
    if len(sys.argv) == 1:
        result = ledger()
    else:
        name, count = sys.argv[1:]
        result = verify(load(Path(name).absolute()), ledger(), int(count))
    print(json.dumps(result, sort_keys=True, allow_nan=False))
