"""Prospective long0 whole-invocation test. Never signal a worker."""
import json

from .co_run import JOBS,ROOT,require,sha
from .co_report import read,parse
from .device_restore import LEVELS,part,opportunity,samples_ok,is_warning

FILES = ("device_cool.py","DEVICE_COOL.md","device_restore.py","garment_live.py","garment_rule.py")


class Rule:
    def __init__(self):
        self.ratio,self.count,self.until,self.streak = 2.,0,0,0
        self.history = []

    def close(self,r,warnings):
        self.count += 1
        n = self.count
        require(r["minute"]==n and 0<=warnings<=r["n"] and
                bool(warnings)==is_warning(r["package"],r["worker"],r["gpu"],r["free"]))
        before = self.ratio
        single = (warnings==1 and r["package"]==83 and samples_ok(r))
        hot = bool(warnings or r["n"]<1000 or r["p95"]>70)
        require(hot==r["hot"])
        if single:
            self.history.append(n)
        elif hot:
            self.until = n+30
        self.history = [i for i in self.history if i>n-30]
        cap = (2.,3.,5.,7.)[min(len(self.history),3)]
        if hot or n<=self.until:
            self.ratio,self.streak = 7.,0
        elif r["median"]>55 or r["p95"]>63:
            self.ratio,self.streak = LEVELS[max(0,LEVELS.index(before)-1)],0
        else:
            self.streak = self.streak+1 if samples_ok(r) and r["package"]<=82 else 0
            if self.streak>=(5 if before==3. else 3):
                self.ratio = max(cap,LEVELS[min(len(LEVELS)-1,LEVELS.index(before)+1)])
                self.streak = 0
        return dict(minute=n,start=before,after=self.ratio,streak=self.streak,cap=cap,
                    alarm=hot,isolated=single,samples=warnings,observed=r["before"])


def evaluate(rows):
    rule = Rule()
    actions = [rule.close(row,count) for row,count in rows]
    original = opportunity([a["observed"] for a in actions]) if actions else None
    proposed = opportunity([a["start"] for a in actions]) if actions else None
    return dict(actions=actions,reference=original,proposed=proposed,
                allowance_ratio=proposed/original if actions else None)


def report():
    from .garment_read import jobs
    runs = jobs("long0","grip")
    first = runs[0]
    d,s = first["device"],first["schedule"]
    parent = JOBS/"cxdual01"/s["folder"]
    require(first["restored"]==0 and s["policy"]["name"]=="steady01" and
            all(sha(read(ROOT/"cx"/p))==v for p,v in s["policy"]["files"].items()))
    docs = [read(parent/f"window-{i+1:04d}.json") for i in range(s["windows"])]
    info = list(map(json.loads,docs))
    data = read(parent/"device.csv")
    require(sha(data)==first["guard_sha256"])
    trace = parse(data if d["exit"]==0 else b"".join(data.splitlines(keepends=True)[:-1]))
    points,cursor = [],0
    for window in info:
        stop = cursor+window["n"]
        points.append((window,part(window,trace[cursor:stop])))
        cursor = stop
    result = evaluate(points)
    ok = (d["exit"]==0 and len(info)>=10 and all(not a["alarm"] or a["isolated"] for a in result["actions"])
          and d["peak_cpu_C"]<85 and s["native"]["overlap"]["peak_logged_C"]<85 and s["p95_C"]<=65
          and s["peak_worker_C"]<=68 and d["peak_gpu_C"]<=67 and d["min_free_MiB"]>=3072
          and 0<s["observed_process_pct"]<=12.5 and s["native"]["change_pp"]>=-2.
          and result["allowance_ratio"]>=1.1)
    return dict(**result,folder=parent.name,batch="cxdual04",source={p:sha(read(ROOT/"cx"/p)) for p in FILES},
                control=first,minutes=len(info),guard_sha256=sha(data),windows=sha(b"".join(docs)),
                schedule_candidate=bool(ok),additional_task_rows=0)


if __name__=="__main__":
    print(json.dumps(report(),indent=2,sort_keys=True,allow_nan=False))
