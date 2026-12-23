"""Ten minutes of CPU workers and one GPU job together, because they share one cooling system.

    python -m simq.load --cpus 0 [--workers N] [--minutes 10] [--gpu-entry M:F --gpu-params JSON]

One command, for the lead, once the agents are idle. The CPU workers rerun requests of the error test with the compiled
stepper (rig.check:timed); the GPU job is by default simq.testing:burn, which draws the full board power, so it is the worst
case for heat. A real job is given with --gpu-entry; it must last the whole time. The test ends early at 90 C package, 85 C
GPU, any new throttle count on any CPU, or when the GPU job or a worker process ends. It has its own queue folder under
work/gpu, so the ordinary queue and its machine.json are left alone. Result: load.json in that folder, also printed.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from . import gpu, store
from .worker import cpu_list, package_c


def throttles():
    out = {}
    for p in Path("/sys/devices/system/cpu").glob("cpu[0-9]*/thermal_throttle/*_throttle_count"):
        out[p.parent.parent.name + "/" + p.name.split("_")[0]] = int(p.read_text())
    return out


def idle():
    """Why this machine is not idle enough for a heat test, or None. Looks at the ordinary queue and the load average."""
    path = store.ROOT.parent / "simq/queue.sqlite"
    if path.exists():
        import sqlite3
        db = sqlite3.connect(f"file:{path}?mode=ro", uri=True, timeout=60)
        n, = db.execute("select count(*) from jobs j join batches b on b.name=j.batch where b.held=0 and j.status in ('queued','running','queued-gpu')").fetchone()
        if n:
            return f"the queue has {n} open jobs"
    busy = os.getloadavg()[0]
    return f"the load average is {busy:.1f}" if busy > 1.5 else None


def private(name):
    """Move this process, and the queue processes it starts, to a queue folder of their own."""
    home = gpu.HOME / f"{name}-{time.strftime('%m%d-%H%M%S')}"
    home.mkdir(parents=True)
    # hold_c is above every limit here: the test must reach a limit and say so, not wait below it.
    (home / "machine.json").write_text(json.dumps(dict(name=name, workers=1, cpus=[], hold_c=200)))
    store.HOME = home
    os.environ["SIMQ_HOME"] = str(home)
    return store.connect()


def fill(db, repeats=8):
    """CPU workload: familiar requests of the error test on the compiled stepper, planning included."""
    from rig import check
    jobs = [dict(r, stepper="c", repeat=k) for k in range(repeats) for r in check.rows(("base", "firstbuild"))]
    n, sha = store.submit(db, "cpu", "pkg1", "HEAD", "rig.check:timed", jobs)
    store.export(sha)               # and its compiled code, before the clock starts
    return n


def start(*args):
    return subprocess.Popen([sys.executable, "-m", "simq", *args], cwd=store.ROOT)


def finish(p):
    p.send_signal(signal.SIGTERM)
    p.wait()


def cool(limit=65., patience=180.):
    end = time.time() + patience
    while package_c() > limit and time.time() < end:
        time.sleep(1)


def hold(seconds, limit_c, processes, board=None, limit_gpu=85.):
    """Watch once a second until the time is over or something says stop. -> summary with samples every 10 s."""
    before, t0, why, temps, gpus, rows, throttled = throttles(), time.time(), None, [], [], [], {}
    while time.time() - t0 < seconds and why is None:
        time.sleep(1)
        c, now = package_c(), throttles()
        temps.append(c)
        g = board.read() if board else None
        if g:
            gpus.append(g)
        if len(temps) % 10 == 1:
            rows.append([round(time.time() - t0), c] + ([g["temp"], g["free"], g["power"], g["util"]] if g else []))
        throttled = {k: now[k] - before[k] for k in now if now[k] != before[k]}
        if c >= limit_c:
            why = f"package {c:.0f} C"
        elif g and g["temp"] >= limit_gpu:
            why = f"GPU {g['temp']} C"
        elif throttled:
            why = f"throttle count on {len(throttled)} sensors"
        else:
            for name, p in processes.items():
                if p.poll() is not None:
                    why = f"{name} ended"
    middle = sorted(temps)[len(temps) // 2]
    out = dict(seconds=round(time.time() - t0), passed=why is None, stopped_by=why, peak_c=max(temps), median_c=middle, throttled=throttled)
    if gpus:
        out.update(peak_gpu_c=max(g["temp"] for g in gpus), least_free_mib=min(g["free"] for g in gpus),
                   mean_gpu_w=round(sum(g["power"] for g in gpus) / len(gpus), 1), mean_gpu_util=round(sum(g["util"] for g in gpus) / len(gpus)))
    return dict(out, columns="s package_c" + (" gpu_c free_mib gpu_w gpu_util" if gpus else ""), samples=rows)


def done(db, batch="cpu"):
    return db.execute("select count(*) from jobs where batch=? and status='done'", (batch,)).fetchone()[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cpus", type=cpu_list, required=True, help="logical CPUs for the workers, e.g. 0 or 16-31")
    ap.add_argument("--workers", type=int, help="default: one per listed CPU")
    ap.add_argument("--minutes", type=float, default=10)
    ap.add_argument("--limit", type=float, default=90, help="package temperature, C")
    ap.add_argument("--gpu-entry", default="simq.testing:burn")
    ap.add_argument("--gpu-params", type=json.loads, help="JSON object; default for burn: all the time, 1024 MiB")
    ap.add_argument("--gpu-cpus", default="26,28", help="monitor,job; keep both out of --cpus")
    ap.add_argument("--anyway", action="store_true", help="start although the machine is not idle")
    a = ap.parse_args()
    n = a.workers or len(a.cpus)
    clash = set(a.cpus[:n]) & set(map(int, a.gpu_cpus.split(",")))
    if clash:
        raise SystemExit(f"CPUs {sorted(clash)} are used by both sides, choose others with --gpu-cpus")
    why = idle()
    if why and not a.anyway:
        raise SystemExit(f"Not started: {why}")
    signal.signal(signal.SIGTERM, signal.default_int_handler)       # so that the finally below also runs on kill
    seconds = 60 * a.minutes
    db = private("load")
    fill(db)
    params = a.gpu_params or dict(s=seconds + 60, mib=1024)
    store.submit(db, "gpu", "pkg1", "HEAD", a.gpu_entry, [params], timeout=seconds + 300, gpu=3328)
    board, log = gpu.Board(), dict(started=time.strftime("%Y-%m-%d %H:%M:%S"), workers=n, cpus=a.cpus[:n], minutes=a.minutes,
                                   limit_c=a.limit, limit_gpu_c=85, gpu=dict(entry=a.gpu_entry, params=params, cpus=a.gpu_cpus))
    cool()
    processes = {}
    try:
        processes["the GPU job"] = start("gpu", "--until-empty", "--cpus", a.gpu_cpus)
        processes["the CPU queue"] = start("run", "--workers", str(n), "--cpus", ",".join(map(str, a.cpus)))
        log.update(hold(seconds, a.limit, processes, board))
        log.update(runs=done(db), runs_per_min=round(60 * done(db) / log["seconds"], 2))
    finally:
        for p in processes.values():
            finish(p)
        board.close()
    ended = [x for x in store.results("gpu")]
    if ended:                                   # only when the job ended by itself or at a limit of the lane
        log["gpu"].update(status=ended[0]["status"], error=ended[0].get("error"), lane=ended[0]["gpu"])
    (store.HOME / "load.json").write_text(json.dumps(log, indent=1))
    print(json.dumps(dict(log, samples=len(log.get("samples", []))), indent=1))
    print("written to", store.HOME / "load.json")
    sys.exit(0 if log.get("passed") else 1)


if __name__ == "__main__":
    main()
