"""Short read-only checks of an identified process group and its active logical CPUs."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import time
from uuid import uuid4

from . import heat_probe as probe


def select():
    matches = []
    for pid in os.listdir("/proc"):
        if pid.isdigit():
            row = probe.sample("/proc/"+pid+"/stat")
            if row and row[0]=="firefox":
                matches.append((row[1],int(pid),row[2]))
    if len(matches)!=1:
        raise ValueError("Require one unambiguous active group")
    _,pid,born = matches[0]
    return pid,born


def clock(fd):
    return int(os.pread(fd,128,0).split()[0])


def stat(fd):
    return probe.decode(os.pread(fd,2048,0))


class Pool:
    def __init__(self,stack,pid):
        self.threads = {}
        root = Path("/proc")/str(pid)/"task"
        tasks = list(root.iterdir())
        if not 0<len(tasks)<=220:
            raise ValueError("Unexpected process size")
        for task in tasks:
            try:
                fd = stack.enter_context((task/"stat").open("rb",buffering=0)).fileno()
                stamp = stack.enter_context((task/"schedstat").open("rb",buffering=0)).fileno()
                _,_,born,lane = stat(fd)
                self.threads[int(task.name)] = fd,stamp,born,lane,clock(stamp)
            except (OSError,ValueError,IndexError):
                pass

    def read(self):
        data = []
        for tid,(fd,stamp,born,lane,before) in list(self.threads.items()):
            try:
                now = clock(stamp)
                if now==before:
                    continue
                _,_,start,last = stat(fd)
                if now<before or start!=born:
                    raise ValueError("Changed process")
                data.append((tid,last,int(last!=lane),now-before))
                self.threads[tid] = fd,stamp,born,last,now
            except (IndexError,OSError,ValueError):
                del self.threads[tid]
        return data


def observe(seconds):
    if len(os.sched_getaffinity(0))!=1:
        raise RuntimeError("Use one observer lane")
    folder = probe.OUT/"focus"
    if folder.resolve()!=folder:
        raise ValueError("Redirected directory")
    folder.mkdir(mode=0o700,exist_ok=True)
    path = folder/(uuid4().hex+".jsonl")
    started,cost = time.monotonic(),time.process_time()
    topology,_ = probe.topology()
    initial = probe.counters(topology)
    pid,birth = select()
    package, = probe.sensors()
    with ExitStack() as stack:
        def handle(p):
            return stack.enter_context(open(p,"rb",buffering=0)).fileno()
        pkg = handle(package)
        machine = handle("/proc/stat")
        group = handle(f"/proc/{pid}/stat")
        pool = Pool(stack,pid)
        out = stack.enter_context(path.open("x"))
        def emit(record):
            print(json.dumps(record,separators=(",",":")),file=out)
        def cpu():
            return probe.components(os.pread(machine,32768,0))
        print(path.name,flush=True)
        emit(dict(utc=time.time(),pid=pid,cores=topology,ticks=probe.HZ,throttle=initial,
                  seconds=seconds,watched=len(pool.threads)))
        last = cpu()
        ticks = stat(group)[1]
        count,peak,delay = 0,0.,.18
        while (now:=time.monotonic())-started<seconds:
            stamp = time.time()
            temperature = int(os.pread(pkg,32,0))/1000.
            if not 0<temperature<94:
                emit(dict(t=stamp,stop_C=temperature))
                raise RuntimeError("Stop on high or invalid reading")
            peak = max(peak,temperature)
            name,total,start,_ = stat(group)
            if name!="firefox" or start!=birth or total<ticks:
                raise ValueError("Group changed")
            values = cpu()
            threads = pool.read()
            end = time.time()
            parts = {k:[a-b for a,b in zip(v,last[k],strict=True)] for k,v in values.items() if v!=last[k]}
            emit(dict(t=stamp,end=end,p=temperature,lanes=parts,ticks=total-ticks,
                      threads=threads,watched=len(pool.threads)))
            last,ticks = values,total
            count += 1
            elapsed = time.monotonic()-started
            if count%10==0:
                out.flush()
                fraction = (time.process_time()-cost)/elapsed
                if elapsed>=4 and fraction>.008:
                    delay = .25
                if (elapsed>=10 and fraction>.012) or (elapsed>=5 and fraction>.03):
                    raise RuntimeError("Stop on observer CPU budget")
            time.sleep(max(.005,now+delay-time.monotonic()))
        elapsed = time.monotonic()-started
        end = probe.counters(topology)
        result = dict(elapsed_s=round(elapsed,3),peak_C=peak,samples=count,
                      cpu_pct=round(100*(time.process_time()-cost)/elapsed,3),
                      throttle_delta={k:n-initial[k] for k,n in end.items() if n!=initial[k]})
        emit(result)
        print(result,flush=True)
        if result["throttle_delta"] or result["cpu_pct"]>1.2:
            raise RuntimeError("Review observation before any further work")


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("seconds",choices=(30,90),type=int)
    observe(cli.parse_args().seconds)
