"""Short, read-only accounting for the missing time in the browser group."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import time
from uuid import uuid4

from . import heat_focus as focus, heat_probe as probe

SECONDS = 30


def migrations(raw):
    """Read a numeric scheduler counter only. Never return task names."""
    for line in raw.splitlines():
        name,sep,value = line.partition(b":")
        if sep and name.strip()==b"se.nr_migrations":
            return int(value)
    raise ValueError("Migration count unavailable")


def account(old,new):
    """Attribute only intervals having an unchanged CPU and migration count."""
    ns,cpu,count = new
    elapsed = ns-(old[0] if old is not None else 0)
    if elapsed<0 or count<0 or (old and count<old[2]):
        raise ValueError("Inconsistent thread clocks")
    proved = count==0 if old is None else (count==old[2] and cpu==old[1])
    return elapsed,cpu,proved


def read_new(path):
    fields = probe.decode((path/"stat").read_bytes())
    a = migrations((path/"sched").read_bytes())
    work = int((path/"schedstat").read_bytes().split()[0])
    b = migrations((path/"sched").read_bytes())
    end = probe.decode((path/"stat").read_bytes())
    if fields[2:]!=end[2:] or a!=b:
        return None
    return fields[2],(work,fields[3],a)


class Born:
    """Export encounter indices, never OS thread IDs or command lines."""
    def __init__(self,pid):
        self.root = Path("/proc")/str(pid)/"task"
        self.first = int(time.clock_gettime(time.CLOCK_BOOTTIME)*probe.HZ)
        self.original = set(os.listdir(self.root))
        if not 0<len(self.original)<=220:
            raise ValueError("Unexpected group width")
        self.history,self.index = {},{}
        self.missed = 0

    def sample(self):
        current = set(os.listdir(self.root))
        if not 0<len(current)<=220 or len(self.index)>500:
            raise ValueError("Unexpected thread population")
        data = []
        for name in sorted(current-self.original):
            try:
                parsed = read_new(self.root/name)
            except (OSError,IndexError):
                parsed = None
            if parsed is None:
                self.missed += 1
                continue
            birth,values = parsed
            key = (name,birth)
            if birth<=self.first:
                continue
            number = self.index.setdefault(key,len(self.index))
            ns,cpu,proved = account(self.history.get(key),values)
            data.append([number,ns,cpu,proved,values[2]])
            self.history[key] = values
        return data


def observe(offset):
    if len(os.sched_getaffinity(0))!=1:
        raise RuntimeError("Pin the observer to one lane")
    folder = probe.OUT/"birth"
    if folder.resolve()!=folder:
        raise ValueError("Redirected trace")
    folder.mkdir(mode=0o700,exist_ok=True)
    dest = folder/(uuid4().hex+".jsonl")
    start,cost = time.monotonic(),time.process_time()
    target = time.time()+15. if offset=="pilot" else float(offset)
    if not 8.<=target-time.time()<=22.:
        raise ValueError("Begin 8 to 22 seconds before the projected pulse")
    cores,_ = probe.topology()
    initial = probe.counters(cores)
    pid,birth = focus.select()
    meter, = probe.sensors()
    with ExitStack() as stack:
        def handle(path):
            return stack.enter_context(open(path,"rb",buffering=0)).fileno()
        pkg,system,group = handle(meter),handle("/proc/stat"),handle(f"/proc/{pid}/stat")
        pool = Born(pid)
        out = stack.enter_context(dest.open("x"))
        def emit(row):
            print(json.dumps(row,separators=(",",":")),file=out,flush=True)
        print(dest.name,flush=True)
        emit(dict(target=target,pilot=offset=="pilot",cores=cores,hz=probe.HZ,
                  initial=len(pool.original),started=time.time()))
        peak,count,period = 0.,0,.025
        while (now:=time.monotonic())-start<SECONDS:
            stamp = time.time()
            p = int(os.pread(pkg,32,0))/1000.
            if not 0.<p<94.:
                emit(dict(t=stamp,stop_C=p))
                raise RuntimeError("High or invalid package temperature")
            name,total,identity,_ = focus.stat(group)
            if name!="firefox" or identity!=birth:
                raise ValueError("Group changed")
            lanes = probe.active_cpus(os.pread(system,32768,0))
            data = pool.sample()
            end = time.time()
            emit(dict(t=stamp,p=p,ticks=total,lanes=lanes,new=data,end=end))
            peak,count = max(peak,p),count+1
            dt = time.monotonic()-start
            used = (time.process_time()-cost)/dt
            if dt>=4. and used>.008:
                period = .05
            if dt>=10. and used>.012 or dt>=5. and used>.03:
                raise RuntimeError("Exceeded observer cost")
            interval = period if abs(stamp-target)<1.6 else .25
            time.sleep(max(.005,now+interval-time.monotonic()))
        after = probe.counters(cores)
        summary = dict(seconds=round(time.monotonic()-start,3),samples=count,peak_C=peak,
                       unseen=pool.missed,created=len(pool.index),min_hz=1/period,
                       cpu_pct=round((time.process_time()-cost)*100/(time.monotonic()-start),3),
                       changes={k:n-initial[k] for k,n in after.items() if n!=initial[k]})
        emit(summary)
        print(summary,flush=True)
        if summary["cpu_pct"]>1.2 or summary["changes"]:
            raise RuntimeError("Review the observation before proceeding")


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("target",help="pilot or projected Unix seconds")
    observe(cli.parse_args().target)
