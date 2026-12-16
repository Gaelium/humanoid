"""cxbrake04. Reuse cxbrake03 and add a separate offline obstruction witness."""
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
from unittest.mock import patch

import mujoco as mj
import numpy as np

from cx import frozen, replay
from . import drive_study as digital, relief, relief_study as prior, response
from . import response_study as first, rolling_store, study, withdraw
from .rolling_store import require

BATCH = "cxbrake04"
OUT = study.SCRATCH/BATCH
FILES = (*prior.FILES,"cxbrake03.json","withdraw_protocol.md","withdraw.py","withdraw_study.py")


def origin(source):
    identity,todo,historical,before = prior.origin(source)
    report = prior.report(identity,todo,historical,before)
    directory = study.ROOT/"cxsense"
    require(report==json.loads((directory/"cxbrake03.json").read_bytes())
            and [k for k,v in report["advance"].items() if v]==["Slow/Proximal"],
            "Require the original response study")
    _,digest,rows = rolling_store.read_journal(prior.OUT,prior.BATCH,todo)
    require(digest==report["rows_sha256"],"Different prior journal")
    jobs = {}
    for scene in first.CASES:
        for mode in "AS":
            key = scene+"/"+mode
            old = key+"/Slow/Proximal"
            case,base,evidence,tick,_,_ = todo[old]
            for policy in withdraw.POLICIES if mode=="A" else ("PathBack",):
                jobs[key+"/"+policy] = case,base,evidence,tick,policy
    spec = dict(proximal=digest,source=source,fable=frozen.FABLE)
    receipt = study.identity(BATCH,spec,[(directory/name).resolve() for name in FILES])
    return receipt,jobs,historical,{r["id"]:r for r in rows}


class Capture(first.Capture):
    """The sender has no reference to this object or to any monitoring data."""
    def __init__(self,policy):
        super().__init__(policy)
        self.wanted,self.sent,self.base = [],[],[]
        self.pairs,self.distances = {},[]

    def drive(self,s,fn,goals,base_x,base_vel,close):
        self.wanted.append(np.array(goals,float).ravel().copy())
        def submitted(servo,targets,x,v,close):
            self.sent.append(targets.copy())
            self.base.append((x,v))
            return fn(servo,targets,x,v,close=close)
        return super().drive(s,submitted,goals,base_x,base_vel,close)

    def sample(self,mon,fn,t,delta,allowed):
        i = len(self.forces)
        pairs = super().sample(mon,fn,t,delta,allowed)
        def measure(a,b):
            return float(mj.mj_geomDistance(mon.m,mon.v,a,b,.05,None))
        for j,pair in enumerate(pairs):
            if digital.blocked(mon,[pair],allowed):
                contact = mon.v.contact[j]
                key = tuple(sorted((int(contact.geom1),int(contact.geom2))))
                if key not in self.pairs:
                    self.pairs[key] = (i,measure(*key))
        alarm = self.remote.alarm
        if alarm is not None and i>=alarm+withdraw.WAIT:
            self.distances.append([measure(*k) for k,(seen,_) in self.pairs.items()
                                   if seen<alarm+withdraw.WAIT])
        return pairs

    def extra(self):
        m = self.remote
        initial = np.empty(0) if m.origin is None else m.origin
        ids = np.asarray([[a,b,t,x] for (a,b),(t,x) in self.pairs.items()],float).reshape(-1,4)
        with tempfile.NamedTemporaryFile(dir=OUT,prefix="clearance-",suffix=".npz",delete=False) as f:
            np.savez(f,q=self.q,wanted=self.wanted,sent=self.sent,base=self.base,origin=initial,
                     step=m.step,lower=m.lower,upper=m.upper,pairs=ids,distance=self.distances)
        p = Path(f.name)
        return dict(file=p.name,sha256=study.digest(p.read_bytes()),samples=len(self.q),reason=m.reason)


def run(case,old,evidence,alarm,policy):
    methods = SimpleNamespace(Request=response.Request,Remote=withdraw.Withdraw,Event=relief.Slow)
    capture = Capture(policy)
    with patch.object(first,"Capture",return_value=capture),patch.object(first,"response",methods), \
            patch.object(first,"OUT",OUT),patch.object(first,"BATCH",BATCH):
        row = first.run(case,old,evidence,alarm,policy)
    return dict(**row,withdraw=capture.extra())


def check_commands(data,policy,tick,reason):
    """Calculate each expected restricted goal independently from the real sender log."""
    goals,sent = data["wanted"],data["sent"]
    n = len(data["q"])
    require(all(np.isfinite(v).all() for v in data.values()) and goals.shape==sent.shape==(n,12)
            and data["base"].shape==(n,2),"Non-finite or incomplete motion")
    if tick is None:
        require(reason=="no alarm" and np.array_equal(goals,sent) and not data["origin"].size
                and not data["distance"].size and not data["pairs"].size,"Unchanged sentinel drift")
        return None
    changed = tick+5
    start = changed+50
    home = data["origin"]
    step = data["step"]
    axes = (0,1,2,6,7,8)
    require(tick>=40 and n>start+80 and home.shape==step.shape==(12,) and
            np.array_equal(goals[:changed],sent[:changed]) and
            np.all(data["base"][changed:]==data["base"][changed]) and data["base"][changed,1]==0
            and np.all(sent[changed:,relief.WRISTS]==sent[changed-1,relief.WRISTS]) and
            np.all(np.abs(np.diff(sent[changed-1:],axis=0))<=step+1.e-12),"Bad trigger or slew")
    delta = goals[tick-40]-goals[tick-8]
    movement = np.zeros(12)
    reached = np.array_equal(sent[start-1],home)
    if policy!="Stay" and reached:
        for arm in (0,6):
            v = delta[arm:arm+3].copy()
            if policy=="LiftBack":
                v = np.array([max(v[0],0.),0.,0.])
            scale = 1.
            for j,value in enumerate(v,arm):
                if value:
                    bound = data["upper" if value>0 else "lower"][j]
                    scale = min(scale,(bound-home[j])/value,step[j]*12/abs(value),
                                (.008 if j==arm else .04)/abs(value))
            movement[arm:arm+3] = scale*v
    wanted = "hold still moving" if not reached else "reversal" if movement.any() else "zero"
    require(reason==wanted,"Inconsistent readiness")
    # A linear ramp into the Proximal hold is limited from the immediately prior reference.
    head = sent[changed-1]
    space = np.arange(1,52)[:,None]*step
    stop = head+np.clip(home-head,-space,space)
    require(np.allclose(stop,sent[changed:start+1],rtol=0.,atol=1.e-12),"Changed hold")
    if reached:
        age = np.minimum(np.arange(n-start),80)
        expected = home+np.sin(np.pi*age[:,None]/160.)**2*movement
        require(np.allclose(expected,sent[start:],rtol=0.,atol=1.e-12)
                and np.all(np.abs(np.diff(sent[start:],axis=0))<=.236*step+1.e-12),
                "Unbounded withdrawal")
    else:
        space = np.arange(1,n-changed+1)[:,None]*step
        require(np.allclose(head+np.clip(home-head,-space,space),sent[changed:],rtol=0.,atol=1.e-12),
                "Unresolved hold changed")
    return dict(reason=reason,offset_mm_mrad=(movement[list(axes)]*1000).tolist(),
                max_rate_fraction=float((np.abs(np.diff(sent[start:],axis=0))/step).max()))


def clearance(data,tick,forces):
    if tick is None:
        return None
    first = tick+50
    pairs = data["pairs"]
    witness = pairs[pairs[:,2]<first]
    dist = data["distance"]
    contact, = np.nonzero(forces[:,0])
    require(len(witness)>0 and dist.shape==(len(forces)-first,len(witness))
            and len(contact) and min(pairs[:,2])==contact[0] and len(forces)>tick+200
            and np.all(dist<=.050001) and np.isfinite(dist).all(),"Missing obstruction evidence")
    valid = bool(np.all(witness[:,3]<=.002))
    last = int(contact[-1])
    gap = dist[tick+200-first:].min(axis=0)
    return dict(first_pairs=witness[:,:2].astype(int).tolist(),new_pairs=len(pairs)-len(witness),
                initial_mm=(1000*witness[:,3]).tolist(),valid=valid,last_after_ms=(last-tick)*5,
                final_mm=(1000*dist[-1]).tolist(),minimum_mm=(1000*gap).tolist(),
                checked_samples=len(forces)-(tick+200),
                clear=bool(valid and last<tick+200 and np.all(gap>=.002)))


def qualify(base,row):
    a,b = base["loads"],row["loads"]
    checks = dict(motion=row["withdrawal"]["reason"]=="reversal",
                  no_new_pairs=row["clearance"]["new_pairs"]==0,
                  clear=row["clearance"]["clear"],events=set(row["events"])<=set(base["events"]),
                  support=row["metrics"]["tip_mm"]>=30.,
                  peak=all(b[k]["peak_N"]<=a[k]["peak_N"] for k in ("first_s","remaining")),
                  first=b["first_s"]["impulse_Ns"]<=1.05*a["first_s"]["impulse_Ns"],
                  remaining=b["remaining"]["impulse_Ns"]<a["remaining"]["impulse_Ns"])
    return dict(passed=all(checks.values()),failed=[k for k,v in checks.items() if not v])


def archive(row,old):
    x,y = digital.telemetry(OUT,row["record"]),digital.telemetry(prior.OUT,old["record"])
    a,b = replay.unpack(OUT,row),replay.unpack(prior.OUT,old)
    require(set(x)==set(y) and all(np.array_equal(x[k],y[k]) for k in x)
            and all(np.array_equal(a[k],b[k]) for k in ("t","phase","qpos","qvel","ctrl","item"))
            and all(row[k]==old[k] for k in ("alarm","changed","metrics","events","event_s","path","credited")),
            "Changed matched reference")


def compare_stay(base,row):
    x,y = (digital.telemetry(OUT,r["record"]) for r in (base,row))
    b,w = (digital.telemetry(OUT,r["withdraw"]) for r in (base,row))
    first = row["alarm"]+60
    require(all(np.array_equal(x[k][:first],y[k][:first]) for k in ("q","applied","u","forces"))
            and all(np.array_equal(b[k],w[k]) for k in ("origin","step","lower","upper","base"))
            and np.array_equal(b["wanted"][:first-4],w["wanted"][:first-4])
            and np.array_equal(b["sent"][:first-4],w["sent"][:first-4])
            and np.array_equal(b["pairs"][b["pairs"][:,2]<first-10],w["pairs"][w["pairs"][:,2]<first-10])
            and np.array_equal(b["distance"][:10],w["distance"][:10]),
            "Different hold before withdrawal")
    return first


def report(identity,jobs,original,previous):
    meta,digest,records = rolling_store.read_journal(OUT,BATCH,jobs)
    require(meta["identity"]==identity and len(records)==8,"Wrong intervention set")
    rows = {r["id"]:r for r in records}
    scores = {}
    passed = {k:True for k in withdraw.POLICIES[1:]}
    for key,row in rows.items():
        case,old,evidence,alarm,policy = jobs[key]
        prefix = key.rsplit("/",1)[0]
        source = original[prefix+("/Original" if alarm is not None else "/Settle")]
        with patch.object(prior,"OUT",OUT):
            score = prior.compare_prefix(row,source,old,evidence,alarm,"Slow")
        data = digital.telemetry(OUT,row["withdraw"])
        trace = digital.telemetry(OUT,row["record"])
        require(np.array_equal(data["q"],trace["q"]),"Wrong drive trace")
        tick = row["alarm"]
        score["withdrawal"] = check_commands(data,policy,tick,row["withdraw"]["reason"])
        score["clearance"] = clearance(data,tick,trace["forces"])
        score["extra_sha256"] = row["withdraw"]["sha256"]
        scores[key] = score
        if alarm is None or policy=="Stay":
            archive(row,previous[prefix+"/Slow/Proximal"])
        else:
            control = prefix+"/Stay"
            score["matched_stay_ticks"] = compare_stay(rows[control],row)
            require(score["clearance"]["first_pairs"]==scores[control]["clearance"]["first_pairs"],
                    "Different initial obstruction")
            score["decision"] = qualify(scores[control],score)
            passed[policy] &= score["decision"]["passed"]
    return dict(batch=BATCH,source=meta["commit"],files_sha256=identity["files_sha256"],
                rows_sha256=digest,prior=identity["spec"],records=scores,advance=passed,
                cpu_s=sum(r["cpu_s"] for r in records),elapsed_s=sum(r["elapsed_s"] for r in records),
                max_rss_kib=max(r["max_rss_kib"] for r in records))


def main():
    mode,stage = sys.argv[1:]
    require(stage in ("check","run","resume","report"),"Use a registered stage")
    if mode=="guard":
        from cx import cool
        cool.MODULES += ("cxsense.withdraw_study",)
        sys.argv[1:] = ["--light","cxsense.withdraw_study","worker",stage]
        cool.main()
        return
    require(mode=="worker" and mj.__version__=="3.3.7" and os.environ.get("CUDA_VISIBLE_DEVICES")==""
            and os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15,
            "Use the native light guard on CPU 28")
    inputs = origin(frozen.activate())
    receipt,jobs = inputs[:2]
    if stage=="check":
        print(json.dumps(dict(actions=len(jobs),source=receipt["files_sha256"],
                              previous=receipt["spec"]["proximal"])))
    elif stage=="report":
        print(json.dumps(report(*inputs),sort_keys=True,allow_nan=False,indent=2))
    else:
        study.checked_log(receipt,stage=="resume",jobs,run)


if __name__=="__main__":
    main()
