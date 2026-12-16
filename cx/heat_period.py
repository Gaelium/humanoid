"""A low-rate census to find brief CPU consumers absent from the busiest process list."""
import argparse
from contextlib import ExitStack
import json
import os
import time
from uuid import uuid4

from . import heat_probe as probe

ROLES = {
    b"Isolated Web Co":"browser content", b"Web Content":"browser content",
    b"Privileged Cont":"browser content", b"WebExtensions":"browser extensions",
    b"unattended-upgr":"unattended upgrades", b"apt-check":"update check",
    b"apt.systemd.dai":"daily packages", b"packagekitd":"package service",
    b"snap-store":"store", b"snapd":"store service", b"dpkg":"package manager",
}


def parse(raw):
    """Serialize only known categories, counters and processor numbers."""
    text,_,tail = raw.rpartition(b") ")
    fields = tail.split()
    label,ticks,birth,lane = probe.decode(raw)
    if int(fields[1])==2:  # direct kernel thread, no user program
        return None
    return (ROLES.get(text.partition(b"(")[2],label),birth,ticks,lane,int(fields[16]))


def census():
    snapshot = {}
    for pid in os.listdir("/proc"):
        if not pid.isdigit() or int(pid)==os.getpid():
            continue
        try:
            with open("/proc/"+pid+"/stat","rb",buffering=0) as f:
                data = parse(f.read(2048))
        except (ValueError,OSError,IndexError):
            continue
        if data is not None:
            snapshot[int(pid)] = data
    return snapshot


def delta(old,new):
    rows = []
    for pid,(label,birth,n,cpu,nice) in new.items():
        before = old.get(pid)
        if before is None or before[:2]!=(label,birth):
            continue
        diff = n-before[2]
        if diff>0:
            rows.append([label,pid,diff,cpu,cpu!=before[3],nice])
    return sorted(rows,key=lambda r:-r[2])


def observe(seconds):
    if len(os.sched_getaffinity(0))!=1:
        raise RuntimeError("Use one observer lane")
    folder = probe.OUT/"census"
    if folder.resolve()!=folder:
        raise ValueError("Redirected trace")
    folder.mkdir(exist_ok=True,mode=0o700)
    path = folder/(uuid4().hex+".jsonl")
    topology,_ = probe.topology()
    initial = probe.counters(topology)
    package, = probe.sensors()
    started,costs = time.monotonic(),time.process_time()
    with ExitStack() as stack:
        out = stack.enter_context(path.open("x"))
        stat = stack.enter_context(open("/proc/stat","rb",buffering=0))
        pkg = stack.enter_context(package.open("rb",buffering=0))
        def emit(row):
            print(json.dumps(row,separators=(",",":")),file=out)
        def cpu():
            return probe.components(os.pread(stat.fileno(),32768,0))
        print(path.name,flush=True)
        emit(dict(utc=time.time(),cores=topology,ticks=probe.HZ,seconds=seconds,throttle=initial))
        last = cpu()
        previous = None
        period,refresh,count,scans,peak = 3.,started,0,0,0.
        while (now:=time.monotonic())-started<seconds:
            value = int(os.pread(pkg.fileno(),32,0))/1000.
            peak = max(value,peak)
            if not 0<value<94:
                emit(dict(t=time.time(),stop_C=value))
                raise RuntimeError("Package sensor trip")
            data = cpu()
            changes = {k:[a-b for a,b in zip(v,last[k],strict=True)] for k,v in data.items() if v!=last[k]}
            last = data
            row = dict(t=time.time(),temp=value,lanes=changes)
            count += 1
            # No census sweep on a warm CPU. Bound the time of each counter read.
            if now>=refresh and value<76:
                begin = time.time()
                current = census()
                end = time.time()
                scans += 1
                if previous is not None:
                    a,b,old = previous
                    row.update(sweep=[a,b,begin,end],seen=len(current),groups=delta(old,current))
                previous = begin,end,current
                refresh = now+period
            emit(row)
            elapsed = time.monotonic()-started
            if count%10==0:
                out.flush()
                fraction = (time.process_time()-costs)/elapsed
                if elapsed>=5 and fraction>.008:
                    period = 4.
                if (elapsed>=10 and fraction>.012) or (elapsed>=5 and fraction>.03):
                    raise RuntimeError("Observer CPU budget")
            time.sleep(max(.005,now+.20-time.monotonic()))
        elapsed = time.monotonic()-started
        end = probe.counters(topology)
        result = dict(elapsed_s=round(elapsed,3),peak_C=peak,samples=count,scans=scans,
                      cpu_pct=round(100*(time.process_time()-costs)/elapsed,3),
                      throttle_delta={k:n-initial[k] for k,n in end.items() if n!=initial[k]})
        emit(result)
        print(result,flush=True)
        if result["throttle_delta"] or result["cpu_pct"]>1.2:
            raise RuntimeError("Review observation before any further work")


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("seconds",choices=(30,90,180),type=int)
    observe(cli.parse_args().seconds)
