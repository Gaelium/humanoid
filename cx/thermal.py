"""Optional Linux CPU thermal supervision for a single registered dynamics launcher.

Only the child group created by this invocation can be paused. Nothing
writes to sysfs or adjusts shared system policy. GPU work is excluded.
The frozen worker's wall time includes pauses. Keep the thermal log.
"""
import argparse
import csv
from datetime import datetime, timezone
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from uuid import uuid4

from .reference import ROOT

HIGH = 84.
COOLED = 76.
INTERVAL = .2


def sensors(root=Path("/sys/class/thermal")):
    paths = []
    for zone in sorted(root.glob("thermal_zone*")):
        kind = (zone/"type").read_text().strip()
        if kind == "x86_pkg_temp":
            paths.append(zone/"temp")
    if not paths:
        raise RuntimeError("No CPU package sensor. Check the host from an authorized session.")
    return paths


def read(paths):
    values = [int(p.read_text())/1000. for p in paths]
    if not values or not all(0 < t <= 130 for t in values):
        raise ValueError("Bad CPU thermal reading")
    return max(values)


def throttled(paused, temperature):
    return temperature > COOLED if paused else temperature >= HIGH


def notify(proc, sig):
    # Only groups we created with start_new_session=True. No PID search.
    if proc.poll() is not None:
        return
    try:
        if os.getpgid(proc.pid) != proc.pid or proc.pid == os.getpgrp():
            raise RuntimeError("Unexpected child process group")
        os.killpg(proc.pid, sig)
    except ProcessLookupError:
        if proc.poll() is None:
            raise


def supervise(child, paths, stream, deadline=120.):
    """Stop the private CPU group for cooling. Interrupt an unserviceable trial safely."""
    log = csv.writer(stream, lineterminator="\n")
    log.writerow(["utc", "seconds", "package_C", "paused", "suspended_s", "max_C"])
    start = time.monotonic()
    peak, suspended = 0., 0.
    since = None
    last = -10.
    try:
        while child.poll() is None:
            raw = read(paths)
            peak = max(raw, peak)
            now = time.monotonic()
            elapsed = now-start
            paused = throttled(since is not None, raw)
            change = paused != (since is not None)
            if change:
                if paused:
                    notify(child, signal.SIGSTOP)
                    since = now
                else:
                    notify(child, signal.SIGCONT)
                    suspended += now-since
                    since = None
            total = suspended + (now-since if paused else 0.)
            if change or elapsed >= last+5.:
                utc = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
                log.writerow([utc, round(elapsed, 3), raw, int(paused), round(total, 3), peak])
                stream.flush()
                last = elapsed
            if paused and now-since > deadline:
                raise RuntimeError("CPU did not cool. Preserve completed cases and resume later.")
            try:
                child.wait(timeout=INTERVAL)
            except subprocess.TimeoutExpired:
                pass
    except BaseException:
        # An interrupted job leaves its start in place and has no terminal observation.
        # Use the child's isolated process group, including all forked simulation workers.
        if child.poll() is None:
            notify(child, signal.SIGTERM)
            notify(child, signal.SIGCONT)
            child.wait(timeout=10)
        raise
    elapsed = time.monotonic()-start
    print(f"CPU supervision {elapsed:.2f} s elapsed, {suspended:.2f} s suspended, "
          f"peak sampled package {peak:.1f} C", flush=True)
    return child.returncode


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("launcher", nargs=argparse.REMAINDER, help="arguments to python -m cx.launch")
    args = p.parse_args()
    if not args.launcher or not args.launcher[0].startswith("cx"):
        p.error("Expected a registered Codex batch")
    if not sys.platform.startswith("linux"):
        p.error("Linux CPU package sensors required")
    paths = sensors()
    c = read(paths)
    if c > COOLED:
        p.error(f"Package currently {c:.1f} C. Allow cooling before starting a CPU trial.")
    folder = ROOT/".local/cxjobs/thermals"
    folder.mkdir(parents=True, exist_ok=True)
    logfile = folder/(str(uuid4())+".csv")
    print(f"CPU package sensors {paths}, start {c:.1f} C, log {logfile.name}", flush=True)
    cmd = [sys.executable, "-B", "-s", "-m", "cx.launch", *args.launcher]
    env = dict(os.environ, CUDA_VISIBLE_DEVICES="")
    def interrupted(sig, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)
    with logfile.open("x", newline="") as out:
        child = subprocess.Popen(cmd, cwd=ROOT, env=env, start_new_session=True)
        raise SystemExit(supervise(child, paths, out))


if __name__ == "__main__":
    main()
