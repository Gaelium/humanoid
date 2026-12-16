"""Secondary wall pacing for a single monitored GPU worker. No authority over stop rules."""
from math import isfinite
from statistics import median

from .co_run import Limit,require
from .feed import save

LEVELS = (7.,5.,3.,2.,1.)


class Recovery:
    """Only the companion wall window changes. The CPU-time budget is always in series."""
    def __init__(self):
        self.ratio = 1.
        self.count = self.cool = self.warm = self.wait_until = 0
        self.last_drop = None
        self.rows = []
        self.first = self.last = None
        self.runtime = 0.
        self.opening = self.ratio
        self.hot = False

    def fallback(self):
        if self.ratio!=7.:
            if self.last_drop is not None and self.count-self.last_drop<=30:
                self.wait_until = self.count+31
            self.last_drop = self.count
        self.ratio = 7.
        self.cool = self.warm = 0
        self.hot = True

    def sample(self,now,package,worker,paused,gpu,free):
        require(isfinite(now) and 0<package<85 and 0<worker<76 and 0<gpu<74
                and isfinite(free) and free>=2304,"Supplemental guard outside range")
        if self.last is not None:
            require(0.<now-self.last<=1.,"Discontinuous companion measurement")
        if self.first is None:
            self.first = now
        elif not paused:
            self.runtime += now-self.last
        self.last = now
        self.rows.append((package,worker,gpu,free))
        if package>=83 or worker>=72 or gpu>=70 or free<2700:
            self.fallback()
        if now-self.first<60.:
            return
        p,w,t,m = zip(*self.rows)
        n = len(p)
        q = sorted(p)[(95*n-1)//100]
        if q>70 or n<1000:
            self.fallback()
        ok = (median(p)<=55 and q<=65 and max(p)<=82 and max(w)<=68 and max(t)<=67
              and min(m)>=3072 and self.runtime>=3.)
        if not self.hot:
            self.warm = self.warm+1 if (q>65 or max(w)>68 or max(t)>67 or min(m)<3072) else 0
            self.cool = self.cool+1 if (ok and self.count>=self.wait_until) else 0
            index = LEVELS.index(self.ratio)
            if self.warm>=2:
                self.ratio = LEVELS[max(0,index-1)]
                self.warm = 0
            if self.cool>=5:
                self.ratio = LEVELS[min(len(LEVELS)-1,index+1)]
                self.cool = 0
        self.count += 1
        row = dict(minute=self.count,begin=self.first,end=now,run_s=self.runtime,n=n,
                   package=max(p),median=median(p),p95=q,worker=max(w),gpu=max(t),free=min(m),
                   before=self.opening,after=self.ratio,cool=self.cool,warm=self.warm,hot=self.hot,
                   blocked=max(0,self.wait_until-self.count))
        self.first,self.runtime,self.rows,self.hot,self.opening = None,0.,[],False,self.ratio
        return row


class Window(Limit):
    def __init__(self,nv,dev,reader,ratio):
        super().__init__(nv,dev,reader,ratio)
        from .co_run import JOBS
        self.folder = JOBS/"cxdual01"/reader.proc.args[-1]
        self.policy = Recovery()
        require(self.policy.ratio==ratio)

    def observe(self,now,temp,worker,paused,load,gpu):
        super().observe(now,temp,worker,paused,load,gpu)
        line = self.policy.sample(now,temp,worker,paused,gpu["temp"],gpu["free"])
        self.ratio = self.policy.ratio
        if line is not None:
            save(self.folder/f"window-{line['minute']:04d}.json",line)
            print("Complete window",line["minute"],"package p95",line["p95"],"worker",
                  line["worker"],"gpu",line["gpu"],"wall rest",self.ratio,flush=True)
