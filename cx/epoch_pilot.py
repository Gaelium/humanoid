"""Witness one light-mode pilot and reserve one continuation after the travel stop."""
from contextlib import ExitStack
import csv
from datetime import datetime
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
from uuid import uuid4

from . import cool, core_watch, device, epoch_native, heat_probe, room_epoch, thermal
from .co_run import GPU_LOCK, JOBS, SECOND, require
from .feed import save
from .reference import ROOT, sha
from .thermal_epoch import BASE, admit_idle, boot, counters, coverage, utc

COMMAND = ["taskset", "-c", "28", "nice", "-n", "15", "python", "-B", "-s", "-m",
           "cx.cool", "--light", "cx.launch", "cxrooms02", "--resume", "--panel", "full", "--limit", "1"]
RETURN = BASE/"pilot205"
FIRST = "D-7932551167190239-room"
ORDER = "5d3e8b7fa79cd716bda4634edbc1878dfe6ec9c42c34769571551b9527152e9c"


def window(before):
    require(len(before["completed"]) == 205 and len(before["pending"]) == 95
            and before["pending"][0] == FIRST
            and room_epoch.fingerprint(before["pending"][:15]) == ORDER,
            "Only the approved next three matched groups are eligible")


def qualified_grip(audit_key, idle):
    """The 296-frame CPU read and sustained device proof must both precede this pilot."""
    from . import cloth_review, device_pacing, epoch_probe
    require(re.fullmatch("audit-[0-9a-f]{32}",audit_key))
    folder = BASE/audit_key
    view = cloth_review.verify(folder)
    source = view["source"]
    require((source["cell"],source["stage"]) == ("combinedlong","grip") and
            view["verified"]["frames"] == 296)
    device_folder = BASE/source["key"]
    start = room_epoch.load(device_folder/"start.json")
    end = room_epoch.load(device_folder/"end.json")
    proof = epoch_probe.verified(start["proof"]["probe"])
    receipt = device_pacing._receipt(audit_key,proof,"grip")
    check = room_epoch.load(folder/"start.json")
    stop = room_epoch.load(folder/"end.json")["stop"]
    require(start["proof"] == proof and start["ratio"] == 7. and "pacing" not in start
            and sha(room_epoch.read(device_folder/"start.json")) == end["files"]["start.json"]
            and start["cell"] == source["cell"] and start["stage"] == "grip"
            and receipt["device"] == source["key"] and receipt["end"] == view["end_sha256"]
            and proof["trace"] == idle["trace"] == check["trace"]
            and proof["boot_sha256"] == idle["boot_sha256"]
            and proof["counters"] == idle["last_counters"] == check["counters"]
            and end["stop"] < check["start"] < stop < time.time())
    return dict(proof=proof, grip=receipt, stop=stop)


def continuation(before, limit, idle):
    """Consume the sole room UUID sealed before the pilot. Never replace a stopped attempt."""
    require(limit == 14 and len(before["completed"]) == 206 and len(before["pending"]) == 94)
    original = room_epoch.load(RETURN/"before.json")
    window(original)
    meta = room_epoch.load(RETURN/"start.json")
    proof = room_epoch.load(RETURN/"end.json")["proof"]
    require(meta["idle"] == idle and room_epoch.verify(original,before,1) == proof["work"]
            and meta["gpu"] == qualified_grip(meta["gpu"]["grip"]["audit"],idle))
    name = meta["room"]
    require(re.fullmatch("room-[a-f0-9]{32}",name) and not (BASE/name).exists()
            and (BASE/name).resolve() == BASE/name)
    return name


def audit(folder, before, *, first="J-5902727713605902-same"):
    text = (folder/"stderr.log").read_text()
    name, = re.findall(r"^CPU \[28\], start [0-9.]+ C, paced True, light True, log "
                       r"(cx\.launch-[0-9a-f]{32}\.csv)$", text, re.M)
    elapsed, rest, peak = re.findall(r"^Elapsed ([\d.]+) s, suspended ([\d.]+) s, "
                                    r"peak CPU package ([\d.]+) C$", text, re.M)[0]
    log = JOBS/"thermals"/name
    require(log.resolve() == log)
    with log.open() as src:
        rows = list(csv.DictReader(src))
    times = [datetime.fromisoformat(r["utc"]).timestamp() for r in rows]
    require(all(r["state"] in ("run", "rest") for r in rows)
            and all(0 < b-a <= 5.5 for a, b in zip(times, times[1:]))
            and max(float(r["peak_C"]) for r in rows) <= float(peak))
    with (folder/"samples.csv").open() as src:
        samples = list(csv.DictReader(src))
    ts = [float(r["utc"]) for r in samples]
    gap = coverage(ts, ts[0], ts[-1])
    work = room_epoch.verify(before, room_epoch.ledger(), 1)
    require(ts[0] <= times[0] <= work["start"] < work["stop"] <= ts[-1]
            and times[-1] <= ts[-1] and work["first"] == first)
    package = max(float(peak), max(float(r["package"]) for r in samples))
    worker = max(float(r["worker"]) for r in samples)
    return dict(guard=name, guard_sha256=sha(log.read_bytes()), elapsed_s=float(elapsed),
                rest_s=float(rest), peak_C=package, worker_C=worker, work=work,
                observer_max_gap_s=gap, passed=package < 85 and worker <= 68,
                sustained_qualification=False)


def run(trace, audit_key):
    require(os.sched_getaffinity(0) == {22} and os.environ.get("CUDA_VISIBLE_DEVICES") == ""
            and BASE.resolve() == BASE and Path(sys.prefix) == ROOT/".venv"
            and not RETURN.exists() and RETURN.resolve() == RETURN)
    check_caps = core_watch.capped_policies()
    idle = admit_idle(trace)
    before = room_epoch.ledger()
    window(before)
    def interrupt(*_):
        raise KeyboardInterrupt()
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, interrupt)
    with ExitStack() as stack:
        locks = [stack.enter_context(device.exclusive(p)) for p in (GPU_LOCK, SECOND)]
        epoch_native.preflight()
        # The unmodified cx.cool process will acquire the exclusive CPU lease itself.
        with device.exclusive(JOBS/"cpu.lock"):
            cool.Maintenance.preflight()
            require(before == room_epoch.ledger())
            gpu = qualified_grip(audit_key,idle)
            check_caps()
        watch, counts = counters()
        require(counts == idle["last_counters"] and idle["boot_sha256"] == boot())
        paths = thermal.sensors()
        roots, sensors = heat_probe.topology()
        worker = sensors[roots[28]]
        folder = RETURN
        folder.mkdir(mode=0o700, parents=True)
        save(folder/"before.json", before)
        save(folder/"start.json", dict(utc=utc(time.time()), command=COMMAND, idle=idle, gpu=gpu,
                                      room="room-"+uuid4().hex,
                                      source=sha(room_epoch.read(ROOT/"cx/epoch_pilot.py"))))
        print("Pilot", folder.name, flush=True)
        try:
            with (folder/"samples.csv").open("x", buffering=1) as out, \
                    (folder/"stdout.log").open("x") as result, (folder/"stderr.log").open("x") as err:
                writer = csv.writer(out, lineterminator="\n")
                writer.writerow(("utc", "package", "worker"))
                start, cost = time.monotonic(), time.process_time()
                next_check = start
                def record():
                    nonlocal next_check
                    temp = thermal.read(paths)
                    lane = core_watch.integer(worker)/1000.
                    now = time.monotonic()
                    writer.writerow((time.time(), temp, lane))
                    watch.check(now)
                    if now >= next_check:
                        check_caps()
                        require(not device.external_busy())
                        next_check = now+.9
                    require(temp < 85. and 0 < lane < 76. and not (JOBS/"pause").exists())
                    if now-start > 30.:
                        require(time.process_time()-cost <= .012*(now-start), "Observer CPU budget")
                record()
                proc = subprocess.Popen(COMMAND, cwd=ROOT, stdout=result, stderr=err,
                                        pass_fds=tuple(lock.fileno() for lock in locks))
                try:
                    while proc.poll() is None:
                        record()
                        try:
                            proc.wait(timeout=.2)
                        except subprocess.TimeoutExpired:
                            pass
                    record()
                finally:
                    if proc.poll() is None:
                        proc.terminate()
                        proc.wait(timeout=15.)
                observer_pct = 100.*(time.process_time()-cost)/(time.monotonic()-start)
                require(proc.returncode == 0, "Inspect the original supervisor output")
            watch.check(time.monotonic(), final=True)
            check_caps()
            require(counters()[1] == counts and idle["boot_sha256"] == boot())
            proof = audit(folder, before, first=FIRST)
        except BaseException as exc:
            save(folder/"stopped.json", dict(utc=utc(time.time()), error=str(exc),
                 files={p.name:sha(p.read_bytes()) for p in folder.iterdir() if p.is_file()}))
            raise
        save(folder/"end.json", dict(proof=proof, observer_cpu_pct=observer_pct, counters=counts,
             files={p.name:sha(p.read_bytes()) for p in folder.iterdir() if p.is_file()}))
        print(json.dumps(proof, sort_keys=True, indent=2))


if __name__ == "__main__":
    name, audit_key = sys.argv[1:]
    run(name,audit_key)
