"""Additional project rest during host activity. No process control or host changes."""
import math
import os
from pathlib import Path
import time

from .heat_probe import components

HZ = os.sysconf("SC_CLK_TCK")
INTERVAL = .20
REST = 3.
PERIOD_S = 1800.34


def pulse_rest(now, anchor):
    """One extra idle interval per observed cycle for at most one day."""
    if anchor is None:
        return False
    offset = now-anchor
    cycle = round(offset/PERIOD_S)
    return 1<=cycle<=48 and -8.<=offset-cycle*PERIOD_S<=6.


def anchor_for(folder):
    marker = folder/"heat"/"period.utc"
    if marker.resolve()!=marker:
        raise ValueError("Unexpected redirected pulse marker")
    try:
        stamp = float(marker.read_text().strip())
    except FileNotFoundError:
        return None
    if not math.isfinite(stamp) or stamp<=0:
        raise ValueError("Invalid observed Unix time")
    return stamp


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
    def __init__(self,path=Path("/proc/stat"),*,anchor=None):
        self.path = path
        self.anchor = anchor
        self.load = Load()
        self.last = None

    def hold(self,now):
        extra = pulse_rest(time.time(),self.anchor)
        if self.last is not None and now-self.last<INTERVAL:
            return extra or now<self.load.until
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
        return extra or now<self.load.until
