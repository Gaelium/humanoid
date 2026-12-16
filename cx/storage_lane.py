"""Passively check only our storage guard's child processes, without running a simulation."""
import json
import os
from pathlib import Path
import time

from .thermal import sensors


def measure(duration=131):
    supervisor = os.getppid()
    root = int(Path(f"/proc/{supervisor}/stat").read_bytes().rpartition(b") ")[2].split()[1])
    lane = sorted(os.sched_getaffinity(root))
    if lane != [22] or sorted(os.sched_getaffinity(0)) != [28]:
        raise RuntimeError("Use the single efficiency lane under test and separate reader lane")
    children = Path(f"/proc/{root}/task/{root}/children")
    pkg, = sensors()
    before, t, rows = time.process_time(), time.monotonic(), {}
    print("Read-only storage observation on CPU 22", flush=True)
    while (now:=time.monotonic())-t < duration:
        for pid in children.read_text().split():
            if int(pid) == supervisor:
                continue
            try:
                comm, _, fields = Path(f"/proc/{pid}/stat").read_bytes().rpartition(b") ")
            except FileNotFoundError:
                continue
            if comm.partition(b"(")[2] != b"du":
                continue
            s = fields.split()
            cpu = int(s[36])
            if int(s[1])!=root or cpu != 22:
                raise RuntimeError("Unverified storage worker affinity")
            elapsed = round(now-t,4)
            r = rows.setdefault(pid,dict(begin=elapsed, first_utc=time.time(), n=0, peak=0))
            r.update(end=elapsed,n=r["n"]+1,ticks=int(s[11])+int(s[12]),logical=cpu,
                     peak=max(r["peak"],int(pkg.read_text())/1000))
        time.sleep(.025)
    cpu = time.process_time()-before
    print(json.dumps(dict(lane=lane, elapsed_s=time.monotonic()-t, observer_cpu_s=cpu,
                          ticks_per_second=os.sysconf("SC_CLK_TCK"), children=list(rows.values()))))
    if len(rows)<4:
        raise ValueError("Too few observed accounting children")


if __name__ == "__main__":
    measure()
