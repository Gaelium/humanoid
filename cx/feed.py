"""Allow the next registered device contact test only across cool and numerically matched work."""
import json
import math
import os
import sys
import time
from unittest.mock import patch

from . import co_run
from .co_run import JOBS,require
from .reference import ROOT, sha

PRIOR = "c945350fe93e1d6b1b5f605c2135850d896b0d3565b35058bb173117ebe18505"
RATIOS = (7,7,5,3,2,1,.5,.25,0,7,7)
DURATION = 15.


def save(p,obj):
    part = p.with_suffix(".part")
    with part.open("x") as f:
        json.dump(obj,f,sort_keys=True,allow_nan=False)
    os.link(part,p)
    part.unlink()


def permit(folder,i):
    save(folder/f"ask-{i}.json",dict(i=i,ratio=RATIOS[i]))
    until = time.monotonic()+10.
    p = folder/f"reply-{i}.json"
    while not p.exists():
        require(time.monotonic()<until,"Guard did not admit the next measurement")
        time.sleep(.04)
    response = json.loads(p.read_bytes())
    require(response["index"]==i and response["ratio"] in (7,RATIOS[i]))
    return response["admit"]


def check_history(rows,prev):
    if not rows:
        return False
    package = sorted(r[0] for r in rows)
    return bool(len(rows)>=200 and prev["wall_s"]>=DURATION and prev["exact"] and prev["n"]>=12
                and 0.<prev["cpu_s"]/prev["wall_s"]<=.125 and
                package[math.ceil(.95*len(rows))-1]<=65 and max(package)<85
                and max(r[1] for r in rows)<=68 and max(r[2] for r in rows)<=67
                and min(r[3] for r in rows)>=3072)


class Stages(co_run.Limit):
    def __init__(self,nv,dev,reader,ratio):
        super().__init__(nv,dev,reader,ratio)
        self.folder = JOBS/"cxdual01"/reader.proc.args[-1]
        self.index,self.rows = 0,[]
        self.cancelled = False
        self.next = 0.

    def observe(self,now,temp,worker,paused,load,gpu):
        super().observe(now,temp,worker,paused,load,gpu)
        self.rows.append((temp,worker,gpu["temp"],gpu["free"]))
        if self.index>=len(RATIOS) or now<self.next:
            return
        self.next = now+.1
        i = self.index
        p = self.folder/f"ask-{i}.json"
        if not p.exists():
            return
        require(p.resolve()==p and json.loads(p.read_bytes())==dict(i=i,ratio=RATIOS[i]))
        allow = True
        if i and RATIOS[i]<7:
            prior = json.loads((self.folder/f"phase-{i-1}.json").read_bytes())
            allow = check_history(self.rows,prior)
        self.ratio = RATIOS[i] if allow else 7
        save(self.folder/f"reply-{i}.json",dict(index=i,admit=allow,ratio=self.ratio,at=now,
             samples=len(self.rows),package_C=max(r[0] for r in self.rows),
             worker_C=max(r[1] for r in self.rows),gpu_C=max(r[2] for r in self.rows)))
        self.index = i+1 if allow else len(RATIOS)
        self.rows = []


def main():
    require(len(sys.argv)==1)
    previous = (ROOT/"cx/results/cxdual01_plate.json").read_bytes()
    require(sha(previous)==PRIOR and json.loads(previous)["eligible"])
    with patch.dict(co_run.TASKS,contact=("cx.co_contact",540.,7.)),patch.object(co_run,"Limit",Stages):
        co_run.launch("contact")


if __name__=="__main__":
    main()
