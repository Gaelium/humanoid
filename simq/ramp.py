"""Worker ramp on chosen logical CPUs: 1, 2, 4, 8 workers, ten minutes each, with the compiled stepper as workload.

    python -m simq.ramp --cpus 16-31 [--steps 1,2,4,8] [--minutes 10] [--limit 90]

For the lead, on an otherwise idle machine. A step fails, and the ramp ends, at the limit (package temperature, C) or at any
new throttle count on any CPU. It submits its own jobs (rig.check:timed on the current commit, planning included) to a queue
folder of its own under work/gpu, so the ordinary queue and its machine.json are left alone. The first N workers go to
different cores and L2 groups where the list allows it. Result: ramp.json in that folder, also printed.
"""
import argparse
import json
import sys
import time

from . import load, store
from .worker import cpu_list


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cpus", type=cpu_list, required=True)
    ap.add_argument("--steps", default="1,2,4,8")
    ap.add_argument("--minutes", type=float, default=10)
    ap.add_argument("--limit", type=float, default=90)
    ap.add_argument("--anyway", action="store_true", help="start although the machine is not idle")
    a = ap.parse_args()
    steps = [int(n) for n in a.steps.split(",")]
    if max(steps) > len(a.cpus):
        raise SystemExit("More workers than CPUs")
    why = load.idle()
    if why and not a.anyway:
        raise SystemExit(f"Not started: {why}")
    db = load.private("ramp")
    load.fill(db, repeats=60)
    log = dict(limit_c=a.limit, minutes=a.minutes, cpus=a.cpus, started=time.strftime("%Y-%m-%d %H:%M:%S"), steps=[])
    for n in steps:
        load.cool()
        before = load.done(db)
        p = load.start("run", "--workers", str(n), "--cpus", ",".join(map(str, a.cpus)))
        try:
            seen = load.hold(60 * a.minutes, a.limit, {"the queue": p})
            runs = load.done(db) - before
        finally:
            load.finish(p)
        log["steps"].append(dict(workers=n, cpus=a.cpus[:n], runs=runs, runs_per_min=round(60 * runs / seen["seconds"], 2), **seen))
        (store.HOME / "ramp.json").write_text(json.dumps(log, indent=1))
        print(json.dumps(dict(log["steps"][-1], samples=len(seen["samples"]))), flush=True)
        if not seen["passed"]:
            break
    print("written to", store.HOME / "ramp.json")
    sys.exit(0 if log["steps"][-1]["passed"] else 1)


if __name__ == "__main__":
    main()
