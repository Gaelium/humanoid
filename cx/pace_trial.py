"""cxpace01. Select only the next adjacent trial or a measured, approved ratio."""
import json
import math
from statistics import mean, median
import sys
import time

from . import heat_probe
from .reference import ROOT, git, sha

BASE = ROOT/".local"/"cxjobs"/"cxpace01"
RATIOS = (7,5,3,2,1)
WORK = {"cpu":("drawer","cup"),"cloth":("deep8","both8")}
BIND = ("PACING.md","pace_trial.py","pace_work.py","device.py","cool.py","gpu.sh",
        "quiet.py","core_watch.py","rooms.py","dynamics.py","cuda_wait.py")


def save(path,data):
    with path.open("x") as handle:
        print(json.dumps(data,sort_keys=True,allow_nan=False),file=handle)


def loads(path):
    if path.resolve()!=path:
        raise ValueError("Unexpected redirected evidence")
    return json.loads(path.read_bytes())


def fingerprint():
    return sha(json.dumps({name:sha((ROOT/"cx"/name).read_bytes()) for name in BIND},
                          sort_keys=True).encode())


def entry(mode,i):
    if mode not in WORK or not 0<=i<16:
        raise ValueError("Unknown or exhausted experiment")
    step,pos = divmod(i,4)
    candidate = pos in (1,2)
    return dict(index=i,mode=mode,case=WORK[mode][pos//2],candidate=candidate,
                ratio=RATIOS[step+candidate])


def window(rows):
    def values(k):
        return [r[k] for r in rows]
    if len(rows)<50:
        raise ValueError("Insufficient thermal coverage")
    temps = sorted(values("package"))
    return dict(samples=len(rows),median_C=median(temps),p95_C=temps[math.ceil(.95*len(temps))-1],
                peak_C=max(temps),worker_C=max(values("worker")),other=mean(values("off")),
                GPU_C=max(values("gpu")),min_free=min(values("free")),
                activity=max(values("activity")),allocation=max(values("allocation")),
                suspended_highs=sum(r["package"]>=85 and r["after_rest_s"]>=2. for r in rows),
                possible_work_highs=sum(r["package"]>=85 and r["after_rest_s"]<2. for r in rows))


def summarize(result,rows):
    t0,start,end = (result[k] for k in ("idle","start","end"))
    if (not t0+14.99<=start<end or result["idle_cpu_s"]>.05 or
            abs(result["wall_s"]-(end-start))>1e-6 or
            not rows or rows[0]["t"]>t0+1. or rows[-1]["t"]<end-.3 or
            any(not 0<b["t"]-a["t"]<=1. for a,b in zip(rows,rows[1:]))):
        raise ValueError("Missing or discontinuous observation")
    idle = window([r for r in rows if t0+3<=r["t"]<t0+13])
    work = window([r for r in rows if start<=r["t"]<=end])
    # The negative control contains no child work even if its guard state is runnable.
    idle["idle_highs"] = idle.pop("possible_work_highs")+idle.pop("suspended_highs")
    return dict(idle=idle,work=work,rise_C=work["p95_C"]-idle["median_C"],
                **{k:v for k,v in result.items() if k not in ("idle","start","end")})


def step(rows):
    if len(rows)!=4:
        raise ValueError("An entire paired step is required")
    mode,i = rows[0]["mode"],rows[0]["index"]
    if i%4 or any(any(r[k]!=v for k,v in entry(mode,i+n).items()) for n,r in enumerate(rows)):
        raise ValueError("Unexpected sequence")
    failures = []
    for r in rows:
        w,d = r["work"],r["idle"]
        if w["p95_C"]>70 or max(d["worker_C"],w["worker_C"])>=76 or w["possible_work_highs"]:
            failures.append(f'work-temperature-{r["index"]}')
        if max(d["peak_C"],w["peak_C"])>=90:
            failures.append(f'package-{r["index"]}')
        if mode=="cloth" and (max(w["GPU_C"],d["GPU_C"])>=74 or
                              min(w["min_free"],d["min_free"])<2048 or
                              min(w["allocation"],w["activity"])<=0):
            failures.append(f'device-{r["index"]}')
    details = []
    control,candidate = (rows[0],rows[3]),(rows[1],rows[2])
    for a,b in zip(control,candidate,strict=True):
        if a["result_sha256"]!=b["result_sha256"] or a["control_sha256"]!=b["control_sha256"]:
            raise ValueError("Unmatched physical results")
        if b["wall_s"]>1.1*a["wall_s"]:
            failures.append("slower-"+a["case"])
        if abs(a["idle"]["median_C"]-b["idle"]["median_C"])>5:
            failures.append("ambient-"+a["case"])
        details.append(dict(case=a["case"],speedup=a["wall_s"]/b["wall_s"],
                            rise_change_C=b["rise_C"]-a["rise_C"],
                            background_change=b["work"]["other"]-a["work"]["other"]))
    old,new = [sum(r["wall_s"] for r in block) for block in (control,candidate)]
    if old<1.10*new:
        failures.append("throughput")
    if mean(r["rise_change_C"] for r in details)>4:
        failures.append("excess-temperature")
    if abs(mean(r["background_change"] for r in details))>.5:
        failures.append("unmatched-background")
    return dict(before=control[0]["ratio"],after=candidate[0]["ratio"],passed=not failures,
                failures=failures,pairs=details,old_s=old,new_s=new,speedup=old/new)


def history(mode):
    if mode not in WORK or BASE.resolve()!=BASE:
        raise ValueError("Unexpected project path")
    root = BASE/mode
    if root.resolve()!=root:
        raise ValueError("Redirected trial folder")
    identity = fingerprint()
    rows,steps = [],[]
    approved = RATIOS[0]
    for i,path in enumerate(sorted(root.glob("[0-9][0-9]"))):
        meta = loads(path/"start.json")
        seal = loads(path/"seal.json")
        if (path.name!=f"{i:02d}" or meta["source"]!=identity or
                any(meta[k]!=v for k,v in entry(mode,i).items()) or
                seal["start"]!=sha((path/"start.json").read_bytes()) or
                seal["result"]!=sha((path/"result.json").read_bytes()) or
                seal["trace"]!=sha((path/"samples.jsonl").read_bytes()) or
                seal["guard"]!=sha((BASE.parent/seal["log"]).read_bytes()) or
                seal["exit"]!=0 or (steps and not steps[-1]["passed"])):
            raise ValueError("Changed evidence, unreviewed stop or invalid promotion")
        rows.append(dict(**meta,**seal["summary"],guard_sha256=seal["guard"],trace_sha256=seal["trace"]))
        if len(rows)%4==0:
            gate = step(rows[-4:])
            steps.append(gate)
            if gate["passed"]:
                approved = gate["after"]
    return dict(mode=mode,source=identity,rows=rows,steps=steps,approved=approved)


class Meter:
    """Additional measurements. The existing thermal controller retains all authority."""
    def __init__(self,mode,log,trial):
        report = history(mode)
        self.trial = trial
        self.rows = []
        self.last_run = 0.
        self.last_load,self.previous,self.background = None,None,0.
        self.bin = []
        self.mode = mode
        self.log = log
        self.lanes = (28,) if mode=="cpu" else (24,28)
        topology,temps = heat_probe.topology()
        self.sensor = temps[topology[28]]
        if trial:
            if report["steps"] and not report["steps"][-1]["passed"]:
                raise RuntimeError("No automatic advance after a failed comparison")
            index = len(report["rows"])
            self.spec = entry(mode,index)
            self.ratio = self.spec["ratio"]
            self.path = BASE/mode/f"{index:02d}"
        else:
            if len(report["rows"])%4 or report["approved"]==7:
                raise ValueError("No complete approved comparison")
            self.ratio = report["approved"]

    def begin(self,env):
        if self.trial:
            self.path.mkdir(parents=True)
            save(self.path/"start.json",dict(**self.spec,source=fingerprint(),
                 commit=git("rev-parse","HEAD").decode().strip(),utc=time.time()))
            env["CX_PACE_INDEX"] = str(self.spec["index"])
            self.out = (self.path/"samples.jsonl").open("x",buffering=1)
        print("Pacing",self.mode,self.ratio,"trial" if self.trial else "qualified",
              file=sys.stderr,flush=True)

    def temperature(self):
        value = int(self.sensor.read_text())/1000.
        if not 0<value<94:
            raise RuntimeError("Invalid or hot worker core")
        return value

    def observe(self,now,temp,worker,paused,load,gpu=None):
        if not paused:
            self.last_run = now
        rest = now-self.last_run
        if self.last_load!=load.last:
            data = load.previous
            if self.previous is not None:
                dt = load.last-self.last_load
                busy = sum(sum(v)-sum(self.previous[k]) for k,v in data.items() if k not in self.lanes)
                self.background = busy/(dt*heat_probe.HZ)
            self.previous,self.last_load = data,load.last
        row = dict(t=now,package=temp,worker=worker,after_rest_s=rest,off=self.background,
                   gpu=gpu["temp"] if gpu else 0,free=gpu["free"] if gpu else 0,
                   allocation=gpu["worker"] if gpu else 0,activity=gpu["util"] if gpu else 0)
        if self.trial:
            self.rows.append(row)
            print(json.dumps(row,separators=(",",":")),file=self.out)
        else:
            self.bin.append(row)
            warm = worker>=76 or temp>=85 and rest<2. or row["gpu"]>=74
            if now-self.bin[0]["t"]>=60.:
                stats = window(self.bin)
                warm |= stats["p95_C"]>70
                print("Production minute",self.ratio,json.dumps(stats,sort_keys=True),file=sys.stderr,flush=True)
                self.bin = []
            if warm and self.ratio<7:
                self.ratio = 7
                print("Restore 1:7",now,temp,worker,file=sys.stderr,flush=True)

    def finish(self,code):
        if not self.trial or code!=0:
            return code
        self.out.close()
        result = summarize(loads(self.path/"result.json"),self.rows)
        log = self.log.relative_to(BASE.parent)
        save(self.path/"seal.json",dict(exit=code,summary=result,log=str(log),
                    start=sha((self.path/"start.json").read_bytes()),
                    result=sha((self.path/"result.json").read_bytes()),
                    guard=sha(self.log.read_bytes()),trace=sha((self.path/"samples.jsonl").read_bytes())))
        print("Matched pacing",self.spec,round(result["wall_s"],3),result["work"],flush=True)
        if self.spec["index"]%4==3:
            gate = history(self.mode)["steps"][-1]
            print("Pacing decision",json.dumps(gate),flush=True)
            if not gate["passed"]:
                return 3
        return code


if __name__=="__main__":
    mode, = sys.argv[1:]
    print(json.dumps(history(mode),sort_keys=True,indent=2,allow_nan=False))
