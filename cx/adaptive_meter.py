"""Native-only observer for the bounded cxpace04 timing control. No process control."""
from collections import Counter
import math
from statistics import mean
import struct

from . import adaptive, heat_probe, pace_trial
from .adaptive import check

SAMPLE = struct.Struct("!dddd?")
ORDER = ("drawer","cup")*7


class Stream:
    """Use one implementation to accumulate live intervals and to read them back."""

    def __init__(self,receipt):
        self.state = adaptive.Recovery(receipt)
        self.windows = []
        self.changes = []
        self.buffer = []
        self.running = self.total = self.last_run = 0.
        self.last = self.start = None
        self.peaks = [0.,0.]
        self.recovered_high = False

    @property
    def ratio(self):
        return self.state.ratio

    def accept(self,now,package,worker,off,paused):
        check(math.isfinite(now) and math.isfinite(off) and now>0 and off>=0 and type(paused) is bool)
        if self.last is None:
            self.last = self.start = now
        else:
            check(0.<now-self.last<=1.)
        before = self.ratio
        self.state.immediate(package,worker)
        if not paused:
            self.last_run = now
            self.running += now-self.last
            self.total += now-self.last
        self.last = now
        self.peaks = [max(self.peaks[0],package),max(self.peaks[1],worker)]
        self.buffer.append(dict(t=now,package=package,worker=worker,off=off,
                                after_rest_s=now-self.last_run,gpu=0,free=0,activity=0,allocation=0))
        if now-self.buffer[0]["t"]>=60.:
            stats = pace_trial.window(self.buffer)
            move = self.state.close(stats,self.running)
            self.windows.append(dict(**move,**stats,running_s=round(self.running,4)))
            self.buffer = []
            self.running = 0.
        if before!=self.ratio:
            self.changes.append((now,self.ratio))
            if self.ratio==7:
                self.recovered_high = True

    def complete(self):
        check(self.start is not None and self.last>self.start)
        partial = None
        if len(self.buffer)>=50:
            partial = pace_trial.window(self.buffer)
        tail_hot = bool(partial and partial["p95_C"]>70. and self.ratio!=7)
        return dict(steps=self.changes,windows=self.windows,peak_C=self.peaks[0],worker_peak_C=self.peaks[1],
                    high_after_recovery=self.recovered_high or tail_hot,permanent_veto=self.state.veto,
                    start=self.start,end=self.last,elapsed_s=self.last-self.start,tail=partial,
                    partial_samples=len(self.buffer),running_s=self.total,rest_s=self.last-self.start-self.total)


class Meter(Stream):
    """Adapter for cool.supervise. Leave all service, load and thermal holds in place."""
    def __init__(self,receipt,out):
        super().__init__(receipt)
        self.out = out
        topology,sensors = heat_probe.topology()
        self.sensor = sensors[topology[28]]
        self.previous = self.stamp = None
        self.off = 0.

    def temperature(self):
        temp = int(self.sensor.read_text())/1000.
        if not 0.<temp<94.:
            raise RuntimeError("Invalid or hot native worker")
        return temp

    def observe(self,now,temp,worker,paused,load):
        if self.stamp!=load.last:
            current = load.previous
            if self.previous is not None:
                dt = load.last-self.stamp
                check(0.<dt<=1. and current.keys()==self.previous.keys())
                ticks = sum(sum(v)-sum(self.previous[k]) for k,v in current.items() if k!=28)
                self.off = ticks/(heat_probe.HZ*dt)
            self.previous,self.stamp = current,load.last
        self.out.write(SAMPLE.pack(now,temp,worker,self.off,paused))
        self.accept(now,temp,worker,self.off,paused)


def reconstruct(receipt,trace):
    check(len(trace)>0 and len(trace)%SAMPLE.size==0)
    state = Stream(receipt)
    for row in SAMPLE.iter_unpack(trace):
        state.accept(*row)
    return state.complete()


def stages(measurements,actions):
    """Time mixed windows separately and keep them in total cost."""
    check(tuple(r["case"] for r in actions)==ORDER)
    changes = measurements["steps"]
    last = measurements["start"]
    rates = []
    for row in actions:
        a,b = row["start"],row["end"]
        check(last<=a<b<=measurements["end"] and abs(row["wall_s"]-(b-a))<1e-6 and
              0.<row["cpu_s"]<=row["wall_s"]+.01)
        last = b
        stage = 7
        for stamp,ratio in changes:
            if a<=stamp<=b:
                stage = "mixed"
                break
            if stamp<a:
                stage = ratio
        rates.append(str(stage))
    return rates


def compare(measurements,actions):
    rates = stages(measurements,actions)
    by_case = {}
    for case in ORDER[:2]:
        cells = {}
        for ratio in ("7","5","3","2","mixed"):
            group = [r for r,s in zip(actions,rates,strict=True) if r["case"]==case and s==ratio]
            if group:
                cells[ratio] = dict(n=len(group),mean_s=mean(r["wall_s"] for r in group),
                                    cpu_s=mean(r["cpu_s"] for r in group))
        by_case[case] = cells
    both = all("7" in v and "2" in v for v in by_case.values())
    net,each = None,{}
    if both:
        each = {k:v["7"]["mean_s"]/v["2"]["mean_s"] for k,v in by_case.items()}
        net = (sum(v["7"]["mean_s"] for v in by_case.values())/
               sum(v["2"]["mean_s"] for v in by_case.values()))
    veto = dict(missing=not both,slow=bool(both and (net<1.1 or min(each.values())<1./1.1)),
                high=measurements["high_after_recovery"],permanent=measurements["permanent_veto"])
    return dict(counts=dict(Counter(rates)),actions=rates,by_case=by_case,speedup=net,individual=each,
                total_action_s=sum(a["wall_s"] for a in actions),veto=veto,passed=not any(veto.values()))
