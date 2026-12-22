"""One-time worker ramp on the Linux laptop: 1, 2, 4, 8 workers, ten minutes each.

    python -m simq.ramp --batch NAME [--steps 1,2,4,8] [--minutes 10] [--limit 90]

A step fails, and the ramp ends, at the limit (package temperature, C) or at any new throttle count on any
CPU. Needs queued jobs and an otherwise idle machine. Writes ramp.json under SIMQ_HOME.
"""
import argparse
import json
from pathlib import Path
import signal
import subprocess
import sys
import time

from . import store
from .worker import package_c


def counts():
    out = {}
    for p in Path("/sys/devices/system/cpu").glob("cpu[0-9]*/thermal_throttle/*_throttle_count"):
        out[p.parent.parent.name + "/" + p.name.split("_")[0]] = int(p.read_text())
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--batch", required=True)
    ap.add_argument("--steps", default="1,2,4,8")
    ap.add_argument("--minutes", type=float, default=10)
    ap.add_argument("--limit", type=float, default=90)
    a = ap.parse_args()
    db = store.connect()
    done = lambda: db.execute("select count(*) from jobs where batch=? and status='done'", (a.batch,)).fetchone()[0]
    log = dict(limit_c=a.limit, minutes=a.minutes, started=time.strftime("%Y-%m-%d %H:%M:%S"), steps=[])
    for n in map(int, a.steps.split(",")):
        before, n0, t0, peak, why, temps = counts(), done(), time.time(), 0., None, []
        p = subprocess.Popen([sys.executable, "-m", "simq", "run", "--workers", str(n)], cwd=store.ROOT)
        while time.time() - t0 < 60 * a.minutes and why is None:
            time.sleep(1)
            c = package_c()
            temps.append(c)
            peak = max(peak, c)
            now = counts()
            new = {k: now[k] - before[k] for k in now if now[k] != before[k]}
            if c >= a.limit:
                why = f"package {c:.0f} C"
            elif new:
                why = f"throttle {new}"
            elif p.poll() is not None:
                why = "queue ended"
        seconds = time.time() - t0
        finished = done() - n0
        p.send_signal(signal.SIGTERM)
        p.wait()
        temps.sort()
        step = dict(workers=n, seconds=round(seconds), peak_c=peak, median_c=temps[len(temps) // 2], runs=finished,
                    runs_per_min=round(60 * finished / seconds, 2), passed=why is None, stopped_by=why)
        log["steps"].append(step)
        (store.HOME / "ramp.json").write_text(json.dumps(log, indent=1))
        print(json.dumps(step), flush=True)
        if why:
            break
        time.sleep(60)


if __name__ == "__main__":
    main()
