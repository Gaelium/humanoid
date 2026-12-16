"""Measured CPU-time trial on a continuous 4,000-exchange serial motion."""
import json
import math
from pathlib import Path
import shutil
import sys
import time
from unittest.mock import patch

from . import co_run
from .co_run import JOBS,ROOT,require,sha
from .feed import save
from .pace_work import CONTROLS,anchored

START = 43201
STRIDE = 800
RATIOS = (1.,.5,0.,.5,1.)
PAIR = "fb4a2973e9cc16e0168978e1a0c92a5d27bd2e819d99bf5f788b16d94befc65f"


def gate(samples,phase):
    part = [s for s in samples if phase["start"]<=s[0]<=phase["stop"]]
    require(phase["n"]==STRIDE and phase["cpu_s"]>0 and phase["stop"]>phase["start"] and
            abs(phase["stop"]-phase["start"]-phase["wall_s"])<.01)
    if not part:
        return dict(valid=False,count=0)
    _,p,w,g,m = zip(*part)
    q = sorted(p)[math.ceil(.95*len(p))-1]
    passed = bool(len(p)>=200 and phase["wall_s"]>=15. and phase["cpu_s"]<=.125*phase["wall_s"]
                  and q<=65 and max(p)<85 and max(w)<=68 and max(g)<=67 and min(m)>=3072)
    return dict(valid=passed,count=len(p),p95_C=q,peak_C=max(p),core_C=max(w),gpu_C=max(g),free=min(m))


class Ladder(co_run.Limit):
    def __init__(self,nv,dev,reader,ratio):
        super().__init__(nv,dev,reader,ratio)
        self.path = JOBS/"cxdual01"/reader.proc.args[-1]
        self.failed = False
        self.next,self.index,self.samples = 0.,0,[]

    def observe(self,now,temp,worker,paused,load,gpu):
        super().observe(now,temp,worker,paused,load,gpu)
        self.samples.append((now,temp,worker,gpu["temp"],gpu["free"]))
        if now<self.next or self.index>len(RATIOS):
            return
        self.next = now+.08
        i = self.index
        ask = self.path/f"ask-{i}.json"
        if not ask.exists():
            return
        require(ask.resolve()==ask and json.loads(ask.read_bytes())=={"stage":i})
        outcome = None
        if i:
            p = json.loads((self.path/f"phase-{i-1}.json").read_bytes())
            require(p["index"]==i-1 and p["ratio"]==self.ratio)
            outcome = gate(self.samples,p)
            self.failed |= not outcome["valid"]
        self.ratio = 1. if self.failed or i==len(RATIOS) else RATIOS[i]
        save(self.path/f"reply-{i}.json",dict(stage=i,ratio=self.ratio,
             failed=self.failed,previous=outcome,applied=now))
        self.index += 1
        self.samples = []


class Groups:
    def __init__(self,folder):
        self.folder = folder
        self.phases = []
        self.tick = START

    def enter(self,i):
        save(self.folder/f"ask-{i}.json",dict(stage=i))
        deadline = time.monotonic()+15.
        f = self.folder/f"reply-{i}.json"
        while not f.exists():
            require(time.monotonic()<deadline,"Missing duty supervisor")
            time.sleep(.03)
        response = json.loads(f.read_bytes())
        self.ratio = response["ratio"]
        require(response["stage"]==i and
                self.ratio==(1. if i==len(RATIOS) or response["failed"] else RATIOS[i]))
        self.start,self.begin,self.cpu = time.monotonic(),time.time(),time.process_time()

    def call(self,original,watch,tick,shell):
        require(tick==self.tick and tick<START+STRIDE*len(RATIOS))
        i,j = divmod(tick-START,STRIDE)
        if j==0:
            self.enter(i)
        valid = original(watch,tick,shell)
        require(valid)
        if j==STRIDE-1:
            stop,end,cpu = time.monotonic(),time.time(),time.process_time()
            phase = dict(index=i,n=STRIDE,ratio=self.ratio,start=self.start,stop=stop,begin=self.begin,
                         end=end,cpu_s=cpu-self.cpu,wall_s=stop-self.start,first=tick+1-STRIDE)
            save(self.folder/f"phase-{i}.json",phase)
            self.phases.append(phase)
            print("Duty",i,self.ratio,round(STRIDE/phase["wall_s"],2),"fresh/s",
                  round(100.*phase["cpu_s"]/phase["wall_s"],2),"CPU percent",flush=True)
        self.tick += 1
        return valid


def run(folder):
    co_run.inherited(folder)
    from .cuda_wait import configure
    wait = configure("block")
    from cxcloth import coupled_study as study
    from robot.weave import device
    from robot import shell_resume
    study.require_guard()
    name,digest = CONTROLS["deep8"]
    control = study.BASE/name
    expected = anchored(ROOT/"cxcloth/results/cxcloth09_deep8_grip.json",digest)
    saved = json.loads((control/"registration.json").read_bytes())["registration"]
    root = study.fingerprint(saved)
    a = study.build(name)
    require(saved["source"]==study.stack_identity() and saved["cell"]==study.serial(a.record)
            and root==expected["root_sha256"])
    study.prerequisite(a,saved["source"])
    _,raw,hashes = study.journal(ROOT/".local/progress",a.row)
    require(study.serial(hashes)==saved["journal"])
    replay = folder/"replay"
    replay.mkdir()
    for i in range(29):
        block = control/f"block-{i:04d}.npz"
        require(block.resolve()==block)
        shutil.copyfile(block,replay/block.name)
    progress = study.Progress(replay,root,study.observer(a),len(a.x),a.m.ngeom)
    require(progress.rewind==START)
    args = study.options(["--cell",name,"--resume","--through","grip"])
    timing,method = Groups(folder),study.Watch.step
    def report(watch,tick,shell):
        return timing.call(method,watch,tick,shell)
    with patch.object(study.Watch,"step",report),device(a.c,1070+len(a.x)//4+64) as meter:
        result = study.serial(study.advance(a,progress,meter,args,folder.name,raw["journal"]))
        timing.enter(len(RATIOS))
    require(result["phase"]=="grip" and result["progress"]["fresh"]==4000 and
            result["performance"]["new_steps"]==240000 and
            all(result[k]==expected[k] for k in ("clock","terminal_rigid_sha256","monitor_events",
                "probe","grip","archive","outcome","lower_lift_mm","lower_drag_mm","interference_tick")) and
            all(v==expected["progress"][k] for k,v in result["progress"].items()
                if k not in {"restored","fresh"}))
    signatures = []
    for i in range(29,49):
        p = f"block-{i:04d}.npz"
        _,target = shell_resume.unpack(control/p)
        _,rebuilt = shell_resume.unpack(replay/p)
        require(target==rebuilt,"Different checkpoint")
        signatures.append(target)
    files = {p:sha((ROOT/"cx"/p).read_bytes()) for p in
             ("DUTY.md","duty.sh","pace_work.py","feed.py","cuda_wait.py")}
    save(folder/"result.json",dict(batch="cxduty01",task="duty",phases=timing.phases,wait=wait,
         control=digest,signatures=signatures,clock=result["clock"],end=result["terminal_rigid_sha256"],
         files=files,additional_task_rows=0))


if __name__=="__main__":
    if len(sys.argv)==1:
        previous = (ROOT/"cx/results/cxdual01_weave.json").read_bytes()
        require(sha(previous)==PAIR and json.loads(previous)["advance"])
        with patch.dict(co_run.TASKS,duty=("cx.duty",1200.,1.)),patch.object(co_run,"Limit",Ladder):
            co_run.launch("duty")
    else:
        name, = sys.argv[1:]
        require(Path(name).name==name and name.startswith("duty-"))
        run(JOBS/"cxdual01"/name)
