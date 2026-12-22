"""Record the real, light-mode CUDA + EGL probe, including an inaccessible host."""
import fcntl
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from uuid import uuid4

from . import device, epoch_native, epoch_read, thermal_epoch
from .co_report import activity, parse, read
from .co_run import JOBS, require
from .feed import save
from .reference import ROOT, sha
from cxcloth.run_records import reconcile

BASE = thermal_epoch.BASE
LOGS = ROOT/".local/cx01/jobs"
CALL = ["bash", "cx/gpu.sh", "probe", "--light"]


def measure(text, reader):
    """Allocation, a device name or an old probe is insufficient."""
    name, = re.findall(r"^Preflight probe (probe-[0-9a-f]{32}\.csv) NVIDIA GeForce RTX 4070 Laptop GPU ",
                       text, re.M)
    allocated, = re.findall(r"^Verified 4194304 values on cuda:0 with NVML process allocation MiB "
                             r"([0-9.]+)$", text, re.M)
    require(float(allocated) > 0 and "EGL NVIDIA GeForce RTX 4070 Laptop GPU/" in text and
            re.search(r"^CUDA driver API [1-9][0-9]+$", text, re.M) and
            re.search(r"^Accelerated environment 1\.20\.1(?:\+cu12)? 1\.9\.0 4\.1\.0 4\.1\.0$", text, re.M))
    measurement, = re.findall("^Device measurements (.+)$", text, re.M)
    stats = json.loads(measurement)
    raw = reader(name)
    reconcile(raw, stats)
    rows = parse(raw)
    require(stats["exit"] == 0 and stats["light"] and stats["paced"] and
            stats["observed_worker_samples"] == sum(r["worker"] > 0 for r in rows) and
            stats["peak_activity_pct"] > 0 and max(r["core_worker"] for r in rows) <= 68
            and max(r["core_guard"] for r in rows) < 76 and not any(r["hold"] for r in rows)
            and stats["peak_gpu_C"] <= 67 and
            stats["min_free_MiB"] >= 3072 and rows[0]["s"] <= 1. and
            0 <= stats["elapsed_s"]-rows[-1]["s"] <= 1.)
    a, b = rows[0]["utc"], rows[-1]["utc"]
    return dict(guard=name, guard_sha256=sha(raw), device=stats, start=a, stop=b,
                values=4194304, driver_EGL=True, sustained_qualification=False, **activity(rows, a, b))


def run(trace):
    require(os.environ.get("CUDA_VISIBLE_DEVICES") != "" and
            not os.environ.get("LIBGL_ALWAYS_SOFTWARE"), "Use a fresh shell without CPU overrides")
    require(BASE.resolve() == BASE and LOGS.resolve() == LOGS)
    idle = thermal_epoch.admit_idle(trace)
    epoch_native.preflight()
    for lock in epoch_read.LOCKS:
        with lock.open("rb") as f:
            fcntl.flock(f, fcntl.LOCK_SH | fcntl.LOCK_NB)
    prior = set(LOGS.glob("gpu-probe-*.log"))
    folder = BASE/("probe-"+uuid4().hex)
    folder.mkdir(parents=True, mode=0o700)
    start = dict(command=CALL, start=time.time(), boot_sha256=idle["boot_sha256"], trace=trace,
                 idle_sha256=idle["sha256"], counters=idle["last_counters"],
                 nodes={n:Path("/dev", n).is_char_device() for n in ("nvidia0", "nvidiactl", "nvidia-uvm")})
    save(folder/"start.json", start)
    print("Fresh probe", folder.name, "device access", start["nodes"], flush=True)
    with (folder/"transcript.log").open("xb") as out:
        code = subprocess.call(CALL, stdout=out, stderr=subprocess.STDOUT, cwd=ROOT)
    raw = read(folder/"transcript.log")
    end = dict(exit=code, stop=time.time(), transcript_sha256=sha(raw),
               start_sha256=sha(read(folder/"start.json")), counters=thermal_epoch.counters()[1])
    produced = set(LOGS.glob("gpu-probe-*.log"))-prior
    try:
        require(code == 0 and start["boot_sha256"] == thermal_epoch.boot() and
                start["counters"] == end["counters"], "Probe rejected")
        log, = produced
        report = measure(read(log).decode(), lambda n:read(JOBS/"device"/n))
        require(start["start"] <= report["start"] < report["stop"] <= end["stop"])
        save(folder/"end.json", dict(**end, report=report, log=log.name, log_sha256=sha(read(log))))
    except BaseException as exc:
        save(folder/"stopped.json", dict(**end, error=str(exc), guards=sorted(p.name for p in produced)))
        print(raw.decode(errors="replace")[-1200:], file=sys.stderr)
        raise
    print(json.dumps(report, sort_keys=True))


def _recorded(key):
    """Check the original CUDA/EGL result and transcript without granting live admission."""
    require(re.fullmatch("probe-[0-9a-f]{32}", key))
    folder = BASE/key
    end = json.loads(read(folder/"end.json"))
    start = json.loads(epoch_read.checked(folder, "start.json", end["start_sha256"]))
    require(re.fullmatch(r"gpu-probe-[0-9]{8}T[0-9]{6}-[0-9]+\.log", end["log"]))
    raw = epoch_read.checked(LOGS, end["log"], end["log_sha256"])
    receipt = measure(raw.decode(), lambda n:read(JOBS/"device"/n))
    require(receipt == end["report"] and raw in epoch_read.checked(folder, "transcript.log",
            end["transcript_sha256"]) and start["command"] == CALL and end["exit"] == 0 and
            start["start"] <= receipt["start"] < receipt["stop"] <= end["stop"] and
            not (folder/"stopped.json").exists())
    return start, end


def verified(key):
    start, end = _recorded(key)
    idle = thermal_epoch.admit_idle(start["trace"])
    require(start["boot_sha256"] == idle["boot_sha256"] and start["idle_sha256"] == idle["sha256"]
            and start["counters"] == end["counters"] == idle["last_counters"])
    return dict(probe=key, receipt=sha(read(BASE/key/"end.json")), counters=start["counters"],
                boot_sha256=idle["boot_sha256"], trace=start["trace"])


if __name__ == "__main__":
    trace, = sys.argv[1:]
    run(trace)
