"""Additional project rest during host activity. No process control or host changes."""
import os
from pathlib import Path

from .heat_probe import components

HZ = os.sysconf("SC_CLK_TCK")
INTERVAL = .20
REST = 3.


class Load:
    """Detect sustained competition, including a single low-priority CPU consumer."""
    def __init__(self,hz=HZ):
        self.hz = hz
        self.busy = False
        self.until = 0.
        self.hits = 0

    def sample(self,now,dt,lanes):
        if not 0.<dt<=1. or self.hz<=0:
            raise ValueError("Missing scheduler interval")
        capacity = dt*self.hz
        total = sum(sum(v) for v in lanes.values())/capacity
        low_priority = max((v[1] for v in lanes.values()),default=0)/capacity
        sustained = total>=1.75
        if low_priority>=.6 or (self.busy and sustained) or total>=3.5:
            self.until = now+REST
            self.hits += 1
        self.busy = sustained
        return now<self.until


class Reader:
    """Poll at most five times per second. Do not depend on process names or affinity."""
    def __init__(self,path=Path("/proc/stat")):
        self.path = path
        self.load = Load()
        self.last = None

    def hold(self,now):
        if self.last is not None and now-self.last<INTERVAL:
            return now<self.load.until
        data = components(self.path.read_bytes())
        if not data:
            raise ValueError("Missing CPU accounting")
        dt = None if self.last is None else now-self.last
        if dt is None or dt>1. or data.keys()!=self.previous.keys():
            # Require a fresh quiet period on startup and after gaps.
            self.load.until = now+REST
            self.load.busy = False
        else:
            changes = {k:[v-u for u,v in zip(self.previous[k],row,strict=True)]
                       for k,row in data.items()}
            self.load.sample(now,dt,changes)
        self.last,self.previous = now,data
        return now<self.load.until
