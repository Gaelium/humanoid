"""Test simulated pre-grasp holds on two registered failures and paired successes."""
import argparse
import json
import os
from pathlib import Path
import tempfile
from unittest.mock import patch

import mujoco as mj
import numpy as np

from cx import frozen, replay
from . import clock_study as clock, drive_alarm, drive_study as digital
from . import response, rolling_store, study, tape, wheels
from .rolling_store import require

BATCH = "cxbrake02"
OUT = study.SCRATCH/BATCH
CASES = ("plate/room","bin/both")
FILES = (*digital.FILES,"cxwheel03.json","cxwheel04.json","response.py","response_study.py",
         "response_protocol.md","tape.py")
METRICS = ("initial_sha256","final_sha256","tip_mm","wheel_slip_mm","wrist_N","wrist_Nm",
           "interference","frames_lost","reference_speed_ratio","duty_ratio","acquired_ms")


def eligible(report):
    records = {r["id"]:r for r in report["records"]}
    observed = {k for k,r in records.items() if r["events_ms"]["collision"] is not None}
    require(len(records)==len(report["records"])==20 and observed=={k+"/A" for k in CASES}
            and report["summary"]==drive_alarm.summarize(report["records"])
            and report["summary"]["Braked"]["budgets"]["remote"]["advance"],
            "Digital evidence does not support a remote response trial")
    return records


def origin(source):
    jobs = clock.jobs()
    identity,previous = digital.origin(source,jobs)
    check = clock.report(source,jobs)
    report = digital.report(identity,previous)
    directory = study.ROOT/"cxsense"
    for data in (check,report):
        require(data==json.loads((directory/(data["batch"]+".json")).read_bytes()),
                "Published digital or clock comparison changed")
    records = eligible(report)
    _,digest,rows = rolling_store.read_journal(digital.OUT,digital.BATCH,previous)
    require(digest==report["rows_sha256"],"Different digital journal")
    evidence = {row["id"]:row["record"] for row in rows}
    todo = {}
    for case in CASES:
        for mode in "AS":
            key = case+"/"+mode
            spec,old,_ = jobs[key]
            require(bool(old["credited"])==(mode=="S"),"Changed sentinel")
            alarm = records[key]["methods"]["Braked"]["alarm_ms"]
            for policy in response.POLICIES if mode=="A" else ("Settle",):
                todo[key+"/"+policy] = spec,old,evidence[key],alarm,policy
    binding = dict(source=source,fable=frozen.FABLE,digital=digest,clock=check["rows_sha256"])
    files = [(directory/name).resolve() for name in FILES]
    return study.identity(BATCH,binding,files),todo


class Capture:
    """Separate the two sensor inputs used by the sender from the offline diagnostics."""
    def __init__(self,policy):
        self.policy = policy
        self.q,self.u,self.forces,self.applied,self.loss = [],[],[],[],[]

    def drive(self,s,fn,goals,base_x,base_vel,close):
        if not self.q:
            self.axes,self.ids,kp,peak = rolling_store.arm_drives(s,s.m)
            self.event = response.Event(s.sensor.res[self.axes],kp,peak,s.kd[self.axes],
                                        s.max_speed[self.axes])
            self.remote = response.Remote(self.policy,s.max_speed,s.qmin,s.qmax)
        i = s.total
        require(i==len(self.q) and s.d.rate==200, "Different servo rate")
        enc = s.sensor.position()[0]
        requested = response.Request(np.array(goals,float).ravel(),base_x,base_vel,close)
        command = self.remote.sender(i,requested)
        result = fn(s,command.joints,command.position,command.velocity,close=command.jaws)
        require(s.delay==4 and not s.stale and s.total==i+1, "Different packet timing")
        self.q.append(enc[self.axes])
        self.u.append(s.previous.copy())
        self.loss.append(s.dropped)
        if self.remote.alarm is None and self.event.observe(self.q[-1],s.previous[self.ids]):
            self.remote.signal(i,enc,s.sensor.odometry()[0])
        return result

    def sample(self,mon,fn,t,delta,allowed):
        pairs = fn(mon,t,delta,allowed)
        require(len(self.u)==len(self.forces)+1 and abs(t*200-len(self.forces))<1.e-6
                and abs(delta-.005)<1.e-9 and len(pairs)==mon.v.ncon, "Scoring clock mismatch")
        self.applied.append(mon.v.ctrl.copy())
        wrench = np.empty(6)
        count = 0
        normal = 0.
        for j,pair in enumerate(pairs):
            if digital.blocked(mon,[pair],allowed):
                mj.mj_contactForce(mon.m,mon.v,j,wrench)
                require(np.isfinite(wrench[0]),"Non-finite contact force")
                count += 1
                normal += max(0.,float(wrench[0]))
        self.forces.append((count,normal))
        return pairs

    def save(self):
        require(len(self.q)==len(self.u)==len(self.forces)>0,"Truncated capture")
        with tempfile.NamedTemporaryFile(dir=OUT,prefix="response-",suffix=".npz",delete=False) as f:
            np.savez(f,q=self.q,u=self.u,applied=self.applied,ids=self.ids,
                     forces=self.forces,loss=self.loss)
        path = Path(f.name)
        return dict(file=path.name,sha256=study.digest(path.read_bytes()),samples=len(self.q))


def validate_execution(result,old):
    # A completed sight action has a numerical pose-score dict under "error".
    # A failed attempt instead returns a textual exception and executed=0.
    score = result.get("error")
    require(result.get("executed")==1 and isinstance(score,dict),
            score if isinstance(score,str) else "Missing sight execution or pose score")
    require(study.compact(score)==study.compact(old["error"]), "Different perception score")


def run(case,old,evidence,alarm,policy):
    from fable import execute,servo,sight
    capture = Capture(policy)
    drive = servo.JointInstrumented.drive
    sample = execute.Monitor.sample
    def drive_hook(s,*args,**kwargs):
        return capture.drive(s,drive,*args,**kwargs)
    def sample_hook(mon,t,delta,allowed):
        return capture.sample(mon,sample,t,delta,allowed)
    mode = old["mode"]
    name = "-".join((old["task"],old["cell"],mode,policy))
    with tape.record(execute,OUT/"tapes",name) as tapes, \
            patch.object(servo.JointInstrumented,"drive",drive_hook), \
            patch.object(execute.Monitor,"sample",sample_hook):
        result, = sight.attempt((case,[mode],{},BATCH))
    validate_execution(result,old)
    recording, = tapes
    require(recording is not None and capture.remote.alarm==(None if alarm is None else alarm//5),
            "Different causal trigger or numerical failure")
    checks = ("task","cell","mode","seed","image_sha256","room","frame_assets_sha256",
              "initial_sha256","estimate","path_sha256","assets_sha256","duration","checks","candidates")
    intervention = policy!="Original" and alarm is not None
    require(intervention==(capture.remote.changed is not None), "Different intervention")
    if not intervention:
        checks += ("events","event_s","metrics","passed","stage","credited")
    for k in checks:
        require(study.compact(old[k])==study.compact(result[k]), "Different action in "+k)
    require(result["metrics"]["initial_sha256"]==old["metrics"]["initial_sha256"],
            "Different initialized geometry")
    return dict(tape=recording,duration=result["duration"],record=capture.save(),
                path=result["path_sha256"],events=result["events"],event_s=result["event_s"],
                metrics={k:result["metrics"][k] for k in METRICS},
                alarm=capture.remote.alarm,changed=capture.remote.changed,
                credited=0 if intervention else result["credited"])


def verify(row,old,evidence,alarm,original):
    z = digital.telemetry(OUT,row["record"])
    baseline = digital.telemetry(digital.OUT,evidence)
    n = len(z["q"])
    tick = row["alarm"]
    require(round(old["duration"]*200)==n==len(baseline["q"])
            and all(len(z[k])==n for k in ("u","forces","applied","loss"))
            and all(np.isfinite(v).all() for v in z.values())
            and row["path"]==old["path_sha256"] and row["duration"]==old["duration"]
            and alarm==(None if tick is None else tick*5), "Altered request, onset or duration")
    delta = response.delivery(original["u"],z["u"],tick,row["changed"])
    boundary = n if delta is None else tick+delta//5
    require(np.array_equal(z["loss"],original["loss"])
            and np.array_equal(z["ids"],original["ids"])
            and all(np.array_equal(z[k][:boundary],original[k][:boundary])
                    for k in ("q","applied","forces")), "Changed inputs before packet delivery")
    blocked = z["forces"][:,0]>0
    require(np.array_equal(z["q"][:boundary],baseline["q"][:boundary])
            and np.array_equal(z["u"][:boundary,z["ids"]],baseline["u"][:boundary])
            and np.array_equal(blocked[:boundary],baseline["disallowed"][:boundary]),
            "Changed archived response inputs")
    decision = drive_alarm.observe(z["q"],z["u"][:,z["ids"]],
                                   *(baseline[k] for k in ("step","kp","peak","kd","velocity")))[0]
    require(decision["Braked"]==alarm,"Different offline alarm")
    prior,actual = replay.unpack(wheels.SOURCE,old),replay.unpack(OUT,row)
    count = (boundary+9)//10
    require(np.array_equal(prior["t"],actual["t"]) and
            all(np.array_equal(prior[k][:count],actual[k][:count])
                for k in ("phase","qpos","qvel","ctrl","item")),
            "Different physical states before control change")
    require(len(prior["t"])==(n+9)//10 and np.array_equal(z["applied"][::10],actual["ctrl"]),
            "Incomplete state tape")
    if delta is None:
        require(row["credited"]==old["credited"] and row["event_s"]==old["event_s"]
                and row["events"]==old["events"] and all(v==old["metrics"][k]
                for k,v in row["metrics"].items()),"Unchanged run drifted")
    else:
        require(not row["credited"],"Interrupted action cannot receive credit")
    return dict(id=row["id"],events=row["events"],event_s=row["event_s"],metrics=row["metrics"],
                alarm_ms=alarm,delivery_ms=delta,credited=row["credited"],path=row["path"],
                force=None if tick is None else response.force_window(z["forces"],tick),
                contacts_ms=drive_alarm.contacts(blocked),samples=n,checked_frames=count,
                frames=len(actual["t"]),matched_ticks=boundary,trace_sha256=row["record"]["sha256"],
                tape_sha256=row["tape"]["sha256"],original_sha256=old["tape"]["sha256"])


def report(identity,todo):
    meta,digest,rows = rolling_store.read_journal(OUT,BATCH,todo)
    require(meta["identity"]==identity and len(rows)==8,"Different intervention protocol")
    records,comparisons = {},{}
    for row in rows:
        key = row["id"]
        _,old,evidence,alarm,policy = todo[key]
        require((row["changed"] is not None)==(policy!="Original" and old["mode"]=="A"),
                "Different registered arm")
        if row["changed"] is None:
            original = digital.telemetry(OUT,row["record"])
        records[key] = verify(row,old,evidence,alarm,original)
        if row["changed"] is not None:
            comparisons[key] = response.compare(records[key.rsplit("/",1)[0]+"/Original"],records[key])
    advance = {p:all(comparisons[k+"/A/"+p]["eligible"] for k in CASES) for p in response.POLICIES[1:]}
    return dict(batch=BATCH,source=meta["commit"],files_sha256=identity["files_sha256"],rows_sha256=digest,
                prior=identity["spec"],records=records,comparisons=comparisons,advance=advance,
                cpu_s=sum(r["cpu_s"] for r in rows),elapsed_s=sum(r["elapsed_s"] for r in rows),
                max_rss_kib=max(r["max_rss_kib"] for r in rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage",choices=("run","resume","report"))
    stage = parser.parse_args().stage
    require(mj.__version__=="3.3.7" and os.environ.get("CUDA_VISIBLE_DEVICES")==""
            and len(os.sched_getaffinity(0))==1,"Use the native supervisor")
    identity,todo = origin(frozen.activate())
    if stage=="report":
        print(json.dumps(report(identity,todo),sort_keys=True,allow_nan=False,indent=2))
        return
    study.checked_log(identity,stage=="resume",todo,run)


if __name__=="__main__":
    main()
