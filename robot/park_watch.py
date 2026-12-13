"""G9b. Reobserve from the parked robot, then plan only the remaining motion."""
from dataclasses import replace
from time import perf_counter

import numpy as np

from . import depth_pose,home,home_domain,home_percept
from .ledger import digest
from .reacquire import RATE,ONSET,Session,discover,planning


def shifted(camera,stop):
    """Project in a nominal horizontal frame. The camera supplies no true base pose."""
    d=np.array([stop,0.,0.])
    return replace(camera,eye=tuple(camera.eye+d),look=tuple(camera.look+d))


def fixed(estimate,stop):
    d=home_domain.shift(estimate,stop-estimate["drive"])
    d["fixed_stop"]=True
    return d


def handover(p):
    return int(round(RATE*p.path.t[p.names.index("Park")+1]))


def same_rest(p,q):
    x,y=handover(p)/RATE,handover(q)/RATE
    _,a,b,vel_a,load_a=p.at(x)
    _,c,d,vel_c,load_c=q.at(y)
    return (not load_a and not load_c and abs(b-d)<1.e-8 and abs(vel_a)+abs(vel_c)<1.e-8
            and np.max(np.abs(a-c))<1.e-8)


class Look(Session):
    def request(self,d):
        start=perf_counter()
        p,info=planning(self.c,d)
        elapsed=perf_counter()-start
        self.ctrl_s+=elapsed
        self.stats["plans"].append(info)
        self.plan_times.append(elapsed)
        if p is None:
            self.fail(info["refusal"])
        return p,info

    def observe(self,stop):
        start=perf_counter()
        image=self.camera.observe(self.m,self.v)
        sensor=shifted(self.camera.cam,stop)
        info=dict(time_s=self.i/RATE,image_sha256=digest(image.astype("<u2").tobytes()),stop_m=stop)
        self.stats["observations"].append(info)
        try:
            d,extra=discover(self.c["task"],sensor,image)
        except depth_pose.Unseen as exc:
            info.update(rejected=str(exc))
            d=None
            self.fail("range")
        else:
            d=fixed(d,stop)
            info.update(estimate=d,detector=extra)
        self.view_s=perf_counter()-start
        self.ctrl_s+=self.view_s
        return d

    def work(self):
        self.plan_times=[]
        self.view_s=0.
        first=self.start()
        if first is None:
            self.fail("range")
            return
        p,decision=self.request(first)
        if not p:
            return
        epoch=handover(p)
        self.attempt_gap_arm=getattr(p,"primary","a")
        for tick in range(epoch):
            self.step(p.at(tick/RATE),p.gap)
        stop=decision["stop_m"]
        self.stats.update(executed=True,park_s=self.i/RATE,hold_s=1.,
                          park_sha256=home.state_hash(self.v))
        fresh=self.observe(stop)
        # Fixed time allowance independent of processor load. Report overruns separately.
        hold=("Parked view",*p.at(epoch/RATE)[1:])
        for _ in range(RATE):
            self.step(hold,p.gap)
        if fresh is None:
            return
        q,next_plan=self.request(fresh)
        if not q:
            return
        if not same_rest(p,q):
            self.fail("join")
            return
        self.stats["matched_join"]=True
        if not self.execute(q,next_plan,handover(q)):
            self.fail("grip_warning")
        if self.stats["max_pre_mm"]>8.:
            self.fail("disturb")

    def finish(self):
        # Pose errors are computed strictly after all decisions, including refusals.
        for v in self.stats["observations"]:
            if "estimate" in v:
                v["score"]=home_percept.pose_score(self.reference,v["estimate"])
        super().finish()
        self.row["performance"].update(parked_depth_s=self.view_s,route_s=self.plan_times)


def solve(c,row,capture=None):
    if (c["mode"]!="A" or c["policy"]!="park" or c["pulse"] not in ONSET or
            c["task"] not in ("block","cup","spoon") or c["cell"]!="nominal"):
        raise ValueError("Use a registered G9b condition")
    run=Look(c,row,capture)
    run.work()
    run.finish()
