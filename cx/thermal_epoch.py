"""Post-reboot evidence. A screen is local to one boot and one continuous observation."""
from bisect import bisect_right
from collections import defaultdict
from datetime import datetime, timezone
import json
from math import isfinite
from pathlib import Path
import re
import sys
import time

from . import core_watch, heat_probe
from .co_run import JOBS, require
from .reference import ROOT, sha

BASE = JOBS/"cxthermal22"
INCIDENT = ROOT/".local/cx01/reboot-20261217T035636Z"
LANES = (24, 26, 28)


def boot():
    return sha(Path("/proc/sys/kernel/random/boot_id").read_bytes())


def utc(t):
    return datetime.fromtimestamp(t, timezone.utc).isoformat(timespec="milliseconds")


def counters():
    """Check completeness against topology, including every logical sibling."""
    roots, _ = heat_probe.topology()
    watch = core_watch.ThrottleWatch()
    require({cpu: core for cpu, core, _ in watch.baseline.values()} == roots
            and set(LANES) <= roots.keys() and len({roots[c] for c in LANES}) == 3,
            "Incomplete CPU counters or changed worker topology")
    values = {}
    for _, core, count in watch.baseline.values():
        require(count >= 0 and values.setdefault(str(core), count) == count,
                "Inconsistent throttle counters on physical siblings")
    return watch, values


def coverage(times, start, stop, gap=1.):
    require(len(times) >= 2 and all(map(isfinite, times)) and
            0 <= times[0]-start <= gap and 0 <= stop-times[-1] <= gap,
            "Incomplete observation boundaries")
    gaps = [b-a for a, b in zip(times, times[1:])]
    require(min(gaps) > 0 and max(gaps) <= gap, "Missing, duplicate or reversed samples")
    return max(max(gaps), times[0]-start, stop-times[-1])


def quiet_minute(r):
    return (r["p95_C"] <= 65 and r["peak_C"] < 85 and r["worker_C"] <= 68
            and r["other"] <= 1.25 and r.get("gpu_C", 0) <= 67
            and r.get("free_MiB", 3072) >= 3072)


def idle(name):
    """Repeat the handoff screen and check actual load and every core channel."""
    require(re.fullmatch(r"[0-9a-f]{32}\.jsonl", name), "Expected a passive capture name")
    path = JOBS/"heat"/name
    require(path.resolve() == path)
    raw = path.read_bytes()
    first, *rows, last = map(json.loads, raw.splitlines())
    start, end = first["utc"], last["end"]
    require(first["sparse"] and first["budget_s"] == 600 and first["lane"] == [22]
            and first["ticks"] == heat_probe.HZ and 600 <= last["seconds"] < 601
            and abs(end-start-last["seconds"]) < .1 and len(rows) == last["samples"],
            "A complete ten-minute idle trace is required")
    roots = first["cores"]
    cores = {str(v) for v in roots.values()}
    require(len(cores) > 0 and cores == first["throttle"].keys())
    lanes = {str(roots[str(i)]) for i in LANES}
    require(len(lanes) == len(LANES))
    gap = coverage([r["t"] for r in rows], start, end)
    readings = [r for r in rows if "sensors" in r]
    core_gap = coverage([r["t"] for r in readings], start, end, 2.)
    require(all(set(r["sensors"]) == cores and all(0 < v < 130 for v in r["sensors"].values())
                for r in readings), "Missing or invalid physical temperature")
    require(all(0 < r["p"] < 130 and "groups" in r and "tasks" in r and
                r["active"].keys() <= roots.keys() for r in rows) and
            max(r["p"] for r in rows) == last["peak"], "Invalid package or task capture")
    events = [r for r in rows if "throttle" in r]
    coverage([r["t"] for r in events] + [end], start, end, 40.)
    changes = []
    previous = first["throttle"]
    for r in events + [last]:
        now = r["throttle"]
        require(set(now) == cores)
        if now != previous:
            changes.append(dict(at=utc(r.get("t", end)), delta={
                k: now[k]-previous[k] for k in now if now[k] != previous[k]}))
        previous = now
    minutes = []
    for i in range(10):
        a = start+60*i
        group = [r for r in rows if a <= r["t"] < a+60]
        temps = sorted(r["p"] for r in group)
        peaks = [r["sensors"][k] for r in group if "sensors" in r for k in lanes]
        busy = sum(sum(r["active"].values()) for r in group)/(60*first["ticks"])
        minutes.append(dict(minute=i+1, count=len(group), peak_C=max(temps),
                            p95_C=temps[(95*len(temps)-1)//100], worker_C=max(peaks), other=busy))
    ok = (not changes and 0 < last["cpu_pct"] <= 1.2 and last["peak"] < 85
          and all(v["count"] >= 225 and quiet_minute(v) for v in minutes[-5:]))
    return dict(trace=name, sha256=sha(raw), start=start, end=end, begin_utc=utc(start), end_utc=utc(end),
                samples=len(rows), peak_C=last["peak"], max_gap_s=gap, core_gap_s=core_gap,
                last_counters=last["throttle"], cores=roots, changes=changes, minutes=minutes,
                observer_cpu_pct=last["cpu_pct"], visible_processes=max(r["scanned"] for r in events),
                screened=ok)


def admit_idle(name):
    """No cross-boot comparison of absolute throttle counts."""
    run = idle(name)
    current = boot()
    require(current != (INCIDENT/"boot-before.sha256").read_text().strip()
            and time.time()-time.clock_gettime(time.CLOCK_BOOTTIME) < run["start"]
            and run["end"] <= time.time(), "This idle observation belongs to another boot")
    _, counts = counters()
    roots, _ = heat_probe.topology()
    require(run["screened"] and run["last_counters"] == counts
            and run["cores"] == {str(k): v for k, v in roots.items()},
            "Idle screen failed, topology changed or a throttle counter advanced")
    return dict(boot_sha256=current, **run)


def weighted_window(rows, times, start, stop):
    """Zero-order hold over actual elapsed intervals, split at window boundaries."""
    require(times[0] <= start < stop <= times[-1], "Missing window boundary")
    lo = bisect_right(times, start)-1
    hi = bisect_right(times, stop)
    seconds = defaultdict(float)
    busy = run = 0.
    for j in range(lo, min(hi, len(rows)-1)):
        dt = min(stop, times[j+1])-max(start, times[j])
        if dt <= 0:
            continue
        seconds[rows[j]["package"]] += dt
        busy += dt*rows[j]["off"]
        # The state recorded at the next poll describes the preceding interval.
        run += dt*(not rows[j+1]["paused"])
    span = stop-start
    require(abs(sum(seconds.values())-span) < .001)
    cumulative = 0.
    for q95, weight in sorted(seconds.items()):
        cumulative += weight
        if cumulative >= .95*span-1e-8:
            break
    section = rows[lo:hi]
    stats = dict(p95_C=q95, peak_C=max(r["package"] for r in section),
                 worker_C=max(r["worker"] for r in section), other=busy/span,
                 run_s=run, samples=len(section))
    if "gpu" in rows[0]:
        stats.update(gpu_C=max(r["gpu"] for r in section),
                     free_MiB=min(r["free"] for r in section),
                     peak_util=max(r["util"] for r in section),
                     peak_allocation=max(r["allocation"] for r in section))
    return stats


def sustained(rows, start, stop, *, work, device=False):
    """Require all covered minutes, the final rolling five and the entire run's peaks."""
    times = [r["t"] for r in rows]
    require(start < stop and all(a < b for a, b in zip(times, times[1:])))
    gap = coverage(times, times[0], times[-1])
    require(times[0] <= start and stop <= times[-1])
    for r in rows:
        require(0 < r["package"] < 130 and 0 < r["worker"] < 130 and
                isfinite(r["off"]) and r["off"] >= 0 and r["paused"] in (0, 1) and
                device == ("gpu" in r), "Incomplete CPU telemetry")
        if device:
            require(0 < r["gpu"] < 100 and 0 <= r["util"] <= 100 and
                    0 <= r["free"] <= 8192 and 0 <= r["allocation"] <= 8192,
                    "Incomplete GPU telemetry")
    n = int((stop-start)//60)
    minutes = [weighted_window(rows, times, start+60*i, start+60*(i+1)) for i in range(n)]
    final = [weighted_window(rows, times, stop-60*i, stop-60*(i-1))
             for i in range(min(n, 5), 0, -1)]
    full = weighted_window(rows, times, times[0], times[-1])
    def useful(r):
        return r["run_s"] > 0 and (not device or (r["peak_util"] > 0 and r["peak_allocation"] > 0))
    failed = [i+1 for i, r in enumerate(minutes) if not (quiet_minute(r) and useful(r))]
    eligible = (work and n >= 30 and not failed and quiet_minute(full)
                and all(quiet_minute(r) and useful(r) for r in final))
    return dict(qualified=bool(eligible), seconds=stop-start, max_gap_s=gap, full=full,
                complete_minutes=n, failed_minutes=failed, minutes=minutes, final_five=final)


if __name__ == "__main__":
    name, = sys.argv[1:]
    print(json.dumps(admit_idle(name), sort_keys=True, indent=2, allow_nan=False))
