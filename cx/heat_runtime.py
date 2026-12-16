"""Bounded per-thread CPU time. Used only beside a separate, unmodified guard."""
import argparse
from contextlib import ExitStack
import json
import os
import time
from uuid import uuid4

from . import heat_probe as probe

LIMIT = 64
ROLES = {b"ThreadPoolForeg":"foreground pool", b"ThreadPoolBackg":"background pool",
         b"Chrome_IOThread":"io", b"Compositor":"compositor", b"V8Worker":"v8"}


def role(data,leader):
    name = data.rpartition(b") ")[0].partition(b"(")[2]
    return "leader" if leader else ROLES.get(name,"other thread")


def choose(groups,tasks):
    """Keep recently busy tasks, group leaders and the busiest editor's full pool if it fits."""
    order = {(pid,birth):(i,name) for i,(pid,birth,name) in enumerate(groups.watch)}
    ids = {pid:rank for (pid,_),(rank,_) in order.items()}
    editors = [pid for (pid,_),(_,name) in order.items() if name=="code"]
    primary = editors[0] if editors else None
    def rank(key):
        pid,tid,_ = key
        return (0 if pid==tid else 1 if key in tasks.watch else 2 if pid==primary else 3,
                ids[pid],tid)
    return sorted((k for k in tasks.ranked if k[0] in ids),key=rank)[:LIMIT]


class Runtime:
    """Open only stat and schedstat files of selected tasks. Bind handles to start ticks."""
    def __init__(self):
        self.handles = ExitStack()
        self.pool = {}

    def close(self):
        self.handles.close()
        self.pool.clear()

    def select(self,groups,tasks):
        self.close()
        names = {pid:name for pid,_,name in groups.watch}
        for pid,tid,start in choose(groups,tasks):
            root = f"/proc/{pid}/task/{tid}"
            try:
                stat = self.handles.enter_context(open(root+"/stat","rb",buffering=0))
                clock = self.handles.enter_context(open(root+"/schedstat","rb",buffering=0))
                raw = stat.read(2048)
                _,_,birth,cpu = probe.decode(raw)
                if birth!=start:
                    continue
                ns = int(clock.read(128).split()[0])
                key = names[pid],pid,tid,role(raw,pid==tid),start
                self.pool[key] = stat.fileno(),clock.fileno(),cpu,ns
            except (OSError,ValueError,IndexError):
                continue

    def update(self):
        out = []
        for key,(stat,clock,cpu,ns) in list(self.pool.items()):
            try:
                total = int(os.pread(clock,128,0).split()[0])
                if total==ns:
                    continue
                _,_,birth,lane = probe.decode(os.pread(stat,2048,0))
                if total<ns or birth!=key[-1]:
                    raise ValueError("Replaced counters")
                self.pool[key] = stat,clock,lane,total
                out.append((*key[:-1],lane,cpu!=lane,total-ns))
            except (OSError,ValueError,IndexError):
                del self.pool[key]
        return out


def observe(seconds):
    if len(os.sched_getaffinity(0))!=1 or probe.OUT.resolve()!=probe.OUT:
        raise RuntimeError("Use one dedicated probe lane and local output")
    started,costs = time.monotonic(),time.process_time()
    roots,_ = probe.topology()
    throttles = probe.counters(roots)
    folder = probe.OUT/"runtime"
    if folder.resolve()!=folder:
        raise ValueError("Redirected observer directory")
    folder.mkdir(mode=0o700,exist_ok=True)
    path = folder/(uuid4().hex+".jsonl")
    package, = probe.sensors()
    watched = probe.Tasks()
    groups = probe.ProcessTicks()
    runtimes = Runtime()
    delay = .20
    count = 0
    refresh = started
    with ExitStack() as stack:
        for reader in (watched,groups,runtimes):
            stack.callback(reader.close)
        f = stack.enter_context(open(path,"x",encoding="utf-8"))
        def emit(value):
            print(json.dumps(value,separators=(",",":"),allow_nan=False),file=f)
        print(path.name,flush=True)
        stat = stack.enter_context(open("/proc/stat","rb",buffering=0))
        def cpu():
            return probe.components(os.pread(stat.fileno(),32768,0))
        emit(dict(cores=roots,hz=probe.HZ,throttle=throttles,seconds=seconds,
                  affinity=list(os.sched_getaffinity(0)),schema=1))
        previous = None
        while (now:=time.monotonic())-started<seconds:
            if now>=refresh:
                # No discovery sweep on a warm processor. Never control any process.
                temp = int(package.read_text())/1000.
                if not 0.<temp<94.:
                    raise RuntimeError("Stop observer and check the guard")
                if temp<70.:
                    watched.discover(groups)
                    runtimes.select(groups,watched)
                    refresh = now+(7.5 if not count else 60.)
                    emit(dict(refresh=time.time(),watch=len(runtimes.pool),groups=len(groups.watch)))
                    previous = None
                else:
                    refresh = now+1.
            begin = time.time()
            current = cpu()
            ticks = groups.update()
            used = runtimes.update()
            end = time.time()
            if previous is not None:
                a,b,prior = previous
                lanes = {k:[v-w for v,w in zip(row,prior[k],strict=True)]
                         for k,row in current.items() if row!=prior[k]}
                emit(dict(t0=a,t1=b,t2=begin,t3=end,lanes=lanes,ticks=ticks,used=used,
                          watched=len(runtimes.pool)))
            previous = begin,end,current
            count += 1
            elapsed = time.monotonic()-started
            cost = time.process_time()-costs
            if count%20==0:
                f.flush()
                if elapsed>=8. and cost/elapsed>.008:
                    delay = .25
                if elapsed>=30. and cost/elapsed>.012:
                    raise RuntimeError("Exceeded 1.2% of one lane")
                if elapsed>=15. and cost/elapsed>.03:
                    raise RuntimeError("Exceeded 3% of one lane")
            time.sleep(max(.005,now+delay-time.monotonic()))
        result = dict(elapsed_s=round(time.monotonic()-started,3),
                      cpu_pct=round(100*(time.process_time()-costs)/(time.monotonic()-started),3),
                      samples=count,throttle=probe.counters(roots))
        emit(result)
        print({k:v for k,v in result.items() if k!="throttle"})
        if result["throttle"]!=throttles or result["cpu_pct"]>1.2:
            raise RuntimeError("Stop and review counters")


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("seconds",choices=(30,180,600,1200,1800,3600),type=int)
    observe(cli.parse_args().seconds)
