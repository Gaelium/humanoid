"""Supplementary idle temperature coverage while the simulator is stopped."""
import fcntl
import json
import os
import time
from contextlib import ExitStack
from uuid import uuid4

from . import heat_probe as probe
from .core_watch import ThrottleWatch


def observe():
    if os.sched_getaffinity(0)!={22}:
        raise ValueError("Use one dedicated idle monitor lane")
    mapping,sensors = probe.topology()
    pkg, = probe.sensors()
    root = probe.OUT/"idle"
    if root.resolve()!=root:
        raise ValueError("Redirected monitor directory")
    root.mkdir(exist_ok=True,mode=0o700)
    path = root/(uuid4().hex+".jsonl")
    with ExitStack() as st:
        lock = st.enter_context((probe.OUT.parent/"cpu.lock").open("r"))
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        counters = ThrottleWatch()
        taps = [pkg,sensors[mapping[10]],sensors[mapping[28]]]
        inputs = [st.enter_context(p.open("rb",buffering=0)) for p in taps]
        out = st.enter_context(path.open("x",buffering=1))
        print(path.name,flush=True)
        start,cpu = time.monotonic(),time.process_time()
        while (now:=time.monotonic())-start<120.:
            values = [int(os.pread(f.fileno(),32,0))/1000 for f in inputs]
            print(json.dumps([time.time(),*values]),file=out)
            if not all(0<v<94 for v in values):
                raise RuntimeError("Hot sensor during idle")
            counters.check(now)
            if now-start>=10 and time.process_time()-cpu>.003*(now-start):
                raise RuntimeError("Idle monitor over 0.3 percent of one lane")
            time.sleep(max(.005,now+.25-time.monotonic()))
        counters.check(time.monotonic(),final=True)
        print("Observer CPU percent",100*(time.process_time()-cpu)/(time.monotonic()-start))


if __name__=="__main__":
    observe()
