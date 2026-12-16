"""Independent synchronous drive readback on exact cxwheel03 actions."""
import argparse
import io
import json
import os
from pathlib import Path
import tempfile
from unittest.mock import patch

import mujoco as mj
import numpy as np

from cx import frozen
from . import alarm_clock, clock_study as clock, drive_alarm as alarms, rolling_store, study
from .rolling_store import require

BATCH = "cxwheel04"
OUT = study.SCRATCH/BATCH
FILES = (*clock.FILES,"drive_study.py","drive_alarm.py","drive_protocol.md")


def origin(source,todo):
    meta,digest,rows = rolling_store.read_journal(clock.OUT,clock.BATCH,todo)
    require(meta["identity"]==clock.identity(source) and len(rows)==20, "Use the complete clock record")
    files = [(study.ROOT/"cxsense"/name).resolve() for name in FILES]
    binding = dict(source=source,fable=frozen.FABLE,clock=digest,revision=meta["commit"])
    return study.identity(BATCH,binding,files),{r["id"]:(r,*todo[r["id"]]) for r in rows}


def telemetry(folder,summary):
    path = folder/summary["file"]
    require(path.parent==folder and path.name==summary["file"] and path.suffix==".npz"
            and path.resolve()==path, "Invalid telemetry path")
    raw = path.read_bytes()
    require(study.digest(raw)==summary["sha256"],"Different drive data")
    with np.load(io.BytesIO(raw),allow_pickle=False) as bundle:
        data = dict(bundle)
    require(len(data["q"])==summary["samples"],"Dropped samples")
    return data


def blocked(monitor, pairs, allowed):
    """Evaluation only. Use the same pad aliases and pair orientation as Monitor."""
    return any(a in monitor.robot and not (a in monitor.ground and b==monitor.floor)
               and (a,b) not in allowed and (b,a) not in allowed for a,b in pairs)


class Readback:
    def __init__(self):
        self.q, self.u, self.touch = [],[],[]

    def drive(self,servo,command,*args,**kwargs):
        if not self.q:
            self.axes, self.ids, self.gain,self.limit = rolling_store.arm_drives(servo,servo.m)
            self.resolution = servo.sensor.res[self.axes]
            self.kd = servo.kd[self.axes]
            self.velocity = servo.max_speed[self.axes]
        require(servo.total==len(self.q) and servo.d.rate==200, "Unexpected drive clock")
        self.q.append(servo.sensor.position()[0][self.axes].copy())
        result = command(servo,*args,**kwargs)
        self.u.append(servo.previous[self.ids].copy())
        require(servo.delay==4 and not servo.stale, "Unexpected delay or stale drive data")
        return result

    def sample(self,mon,fn,t,delta,allowed):
        pairs = fn(mon,t,delta,allowed)
        require(len(self.u)==len(self.touch)+1 and abs(t*200-len(self.touch))<1.e-6
                and abs(delta-.005)<1.e-9, "Scoring clock mismatch")
        self.touch.append(blocked(mon,pairs,allowed))
        return pairs

    def store(self):
        require(len(self.q)==len(self.u)==len(self.touch)>0, "Incomplete clock trace")
        with tempfile.NamedTemporaryFile(dir=OUT,prefix="drive-",suffix=".npz",delete=False) as f:
            np.savez(f,q=np.asarray(self.q),u=np.asarray(self.u),step=self.resolution,
                     kp=self.gain,peak=self.limit,kd=self.kd,velocity=self.velocity,
                     disallowed=np.asarray(self.touch,bool))
        path = Path(f.name)
        return dict(file=path.name,sha256=study.digest(path.read_bytes()),samples=len(self.q))


def compare(prior,repeated,record,old):
    original = telemetry(clock.OUT,prior["telemetry"])
    replayed = telemetry(OUT,repeated["telemetry"])
    require(set(original)==set(replayed)
            and all(np.array_equal(v,replayed[k]) for k,v in original.items())
            and all(prior[k]==repeated[k] for k in ("tape","checked","path","final","phases")),
            "High-rate historical inputs changed")
    stream = telemetry(OUT,record)
    labels = stream.pop("disallowed")
    require(len(stream["q"])==len(original["q"])==len(labels) and
            all(np.array_equal(stream[k],original[k]) for k in ("step","kp","peak")),
            "Unmatched digital stream")
    clocks,axes = alarms.observe(**stream)
    clocks["Proxy"] = alarm_clock.observe(**original)[1,0]
    prior_phase, = [p for p in prior["phases"] if p["hz"]==200]
    require(prior_phase["alarm_ms"]==clocks["Proxy"],"Different original proxy")
    times = {k:alarm_clock.millis(old["event_s"] or {},k) for k in ("collision","tip","traction")}
    contacts = alarms.contacts(labels)
    require(contacts["reported"]==times["collision"], "Reconstructed disallowed contact differs")
    return dict(tape=prior["tape"],samples=len(labels),events_ms=times,contacts_ms=contacts,
                original_sha256=prior["telemetry"]["sha256"],words_sha256=record["sha256"],
                braked_axes_ms=axes, methods={k:alarms.score(clocks[k],times) for k in alarms.METHODS})


def run(prior,case,old,result):
    from fable import execute, servo
    reader = Readback()
    drive = servo.JointInstrumented.drive
    sample = execute.Monitor.sample
    def drive_hook(s,*args,**kwargs):
        return reader.drive(s,drive,*args,**kwargs)
    def score_hook(mon,t,delta,allowed):
        return reader.sample(mon,sample,t,delta,allowed)
    # Only redirect the new run's private output. Preserve the original journal.
    with patch.object(clock,"OUT",OUT),patch.object(servo.JointInstrumented,"drive",drive_hook), \
            patch.object(execute.Monitor,"sample",score_hook):
        repeated = clock.run(case,old,result)
    record = reader.store()
    return dict(repeated=repeated,record=record,comparison=compare(prior,repeated,record,old))


def report(identity,todo):
    meta,digest,rows = rolling_store.read_journal(OUT,BATCH,todo)
    require(meta["identity"]==identity,"Changed diagnostic protocol")
    records = []
    for row in rows:
        prior,_,old,_ = todo[row["id"]]
        data = compare(prior,row["repeated"],row["record"],old)
        require(data==row["comparison"],"Readback changed")
        records.append(dict(id=row["id"],**data))
    require(len(records)==20 and sum(r["samples"] for r in records)==85254,
            "Incomplete observations")
    return dict(batch=BATCH,source=meta["commit"],files_sha256=identity["files_sha256"],rows_sha256=digest,
                prior=identity["spec"],records=records,summary=alarms.summarize(records),
                cpu_s=sum(r["cpu_s"] for r in rows),elapsed_s=sum(r["elapsed_s"] for r in rows),
                max_rss_kib=max(r["max_rss_kib"] for r in rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage",choices=("prefix","resume","report"))
    stage = parser.parse_args().stage
    require(mj.__version__=="3.3.7" and os.environ.get("CUDA_VISIBLE_DEVICES")==""
            and len(os.sched_getaffinity(0))==1,"Use the native supervisor")
    source = frozen.activate()
    identity,todo = origin(source,clock.jobs())
    if stage=="report":
        print(json.dumps(report(identity,todo),sort_keys=True,allow_nan=False,indent=2))
        return
    if stage=="prefix":
        todo = dict(list(todo.items())[:2])
    study.checked_log(identity,stage=="resume",todo,run)


if __name__=="__main__":
    main()
