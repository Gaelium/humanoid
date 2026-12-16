"""Look for transient host tasks that disappear between low-rate discovery passes."""
import argparse
import json
import os
import time
from uuid import uuid4

from .heat_probe import OUT, decode
from .thermal import sensors


def last_tid():
    # Kernel process/thread counter only. No arguments, files, environment or tracing.
    with open("/proc/loadavg","rb",buffering=0) as f:
        return int(f.read(256).split()[-1])


def details(tid):
    try:
        with open(f"/proc/{tid}/task/{tid}/stat","rb",buffering=0) as f:
            raw = f.read(2048)
        label,ticks,born,cpu = decode(raw)
        info = raw.rpartition(b") ")[2].split()
        return dict(name=label,pid=int(tid),parent=int(info[1]),state=info[0].decode(),
                    ticks=ticks,born=born,logical=cpu)
    except (ValueError,OSError,IndexError):
        return None


def transient(seconds):
    if len(os.sched_getaffinity(0)) != 1 or OUT.resolve() != OUT:
        raise RuntimeError("Use a single observer lane")
    package, = sensors()
    OUT.mkdir(exist_ok=True)
    path = OUT/("bursts-"+uuid4().hex+".jsonl")
    print(path.name,flush=True)
    start = time.monotonic()
    base = time.process_time()
    newest = last_tid()
    pending = {}
    captures = 0
    with open(package,"rb",buffering=0) as probe, path.open("x",buffering=1) as out:
        while (t:=time.monotonic())-start < seconds:
            temp = int(os.pread(probe.fileno(),32,0))//1000
            greatest = last_tid()
            if newest < greatest:
                pending.update((pid,t) for pid in range(max(newest+1,greatest-63),greatest+1))
            newest = greatest
            if 0 < temp < 94:
                rows = []
                for pid,since in list(pending.items())[-64:]:
                    task = details(pid)
                    if task is None or t-since>2.:
                        del pending[pid]
                    elif task["ticks"]>=2 or task["state"]=="R":
                        rows.append(task)
                if len(pending)>64:
                    pending = dict(list(pending.items())[-64:])
                if rows or temp>=80:
                    print(json.dumps(dict(t=time.time(),p=temp,threads=rows)),file=out)
                    captures += 1
            elapsed = time.monotonic()-start
            if elapsed > 5 and (time.process_time()-base)/elapsed>.008:
                raise RuntimeError("Transient check exceeded 0.8% of one lane")
            time.sleep(.06)
        result = dict(end=time.time(),samples=captures,cpu_pct=round(100*(time.process_time()-base)/elapsed,3))
        print(json.dumps(result),file=out)
        print(result)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("seconds",type=int,choices=(90,180,600))
    transient(p.parse_args().seconds)
