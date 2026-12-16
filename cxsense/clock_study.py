"""Sample the existing arm inputs at 200 Hz during exact native execution replays."""
import argparse
import io
import json
import os
from pathlib import Path
import tempfile
from unittest.mock import patch

import mujoco as mj
import numpy as np

from cx import frozen, replay
from . import actions, alarm_clock, rolling_store, study, wheels
from .rolling_store import require

BATCH = "cxwheel03"
OUT = study.SCRATCH/BATCH
FILES = (*rolling_store.FILES, "alarm_clock.py", "clock_study.py", "clock_protocol.md",
         "cxwheel02.json", "actions.py", "handle.py", "../cx/frozen.py","../cx/reference.py")


def identity(source):
    files = [(study.ROOT/"cxsense"/name).resolve() for name in FILES]
    return study.identity(BATCH,dict(fable=frozen.FABLE,fingerprint=source,
                                    strides=list(alarm_clock.STRIDES), budgets=alarm_clock.BUDGETS),files)


def jobs():
    from fable import sight
    panel = json.loads((study.ROOT/"cxsense/cxwheel02.json").read_bytes())
    require(panel["matches"] and panel["latch_pass"] and len(panel["recordings"])==20,
            "Require the complete earlier recordings")
    origin, unique, _ = wheels.ledger()
    require(origin==rolling_store.expected()["rows_sha256"], "Original journal changed")
    lookup = {(v["task"],v["cell"]):v for v in sight.requests()}
    entries = {}
    for result in sorted(panel["recordings"],key=lambda v:v["contact_s"] is None):
        old = unique.pop(result["tape"])
        key = old["task"],old["cell"]
        require("/".join(key)==result["request"] and old["mode"]==result["mode"],
                "Tape belongs to another request")
        entries[result["request"]+"/"+result["mode"]] = lookup[key],old,result
    require(not unique and len(entries)==20 and sum(r["contact_s"] is not None for _,_,r in entries.values())==2,
            "Incorrect action selection")
    return entries


class Capture:
    fps = 200

    def __init__(self, previous):
        self.previous = previous
        self.count = 0
        self.checked = 0
        self.position = []
        self.applied = []

    def record(self, task, t, values, phase):
        servo = task.mon.servo
        sensor = servo.sensor
        i = self.count
        if not i:
            self.axes,self.ids,self.gain,self.peak = rolling_store.arm_drives(servo,task.m)
            self.step = sensor.res[self.axes].copy()
        require(abs(t*self.fps-i)<1.e-6 and servo.total==i+1 and servo.delay==4,
                "Discontinuous or differently delayed action")
        self.position.append(sensor.position()[0][self.axes].copy())
        self.applied.append(task.v.ctrl[self.ids].copy())
        self.count += 1
        if i%10:
            return
        n = self.checked
        z = self.previous
        require(n<len(z["t"]) and abs(z["t"][n]-t)<1.e-8 and z["phase"][n]==phase
                and all(np.array_equal(z[k][n],getattr(task.v,k)) for k in ("qpos","qvel","ctrl"))
                and np.array_equal(z["item"][n],task.item.xpos), "Different archived physical state")
        self.checked += 1

    def store(self, duration):
        require(self.checked==len(self.previous["t"]) and self.count==round(duration*self.fps),
                "Incomplete capture")
        channels = dict(q=np.array(self.position),u=np.array(self.applied),
                        step=self.step,kp=self.gain,peak=self.peak)
        with tempfile.NamedTemporaryFile(dir=OUT,prefix="clock-",suffix=".npz",delete=False) as f:
            np.savez(f,**channels)
        path = Path(f.name)
        return channels, dict(file=path.name,sha256=study.digest(path.read_bytes()),samples=self.count)


def phases(channels, old, result):
    decisions = alarm_clock.observe(**channels)
    reference = alarm_clock.millis(result,"alarm_s")
    require(decisions[10,0]==reference,"Different 20 Hz reference decision")
    times = old["event_s"] or {}
    require(times.get("collision")==result["contact_s"],"Different observed contact")
    return alarm_clock.score(decisions,times)


def run(case, old, result):
    from fable import sight, execute
    stream = Capture(replay.unpack(wheels.SOURCE,old))
    prior = execute.run
    def observe(*args,**kwargs):
        return prior(*args,capture=stream,film=Capture.record,**kwargs)
    mode = old["mode"]
    with patch.object(execute,"run",observe):
        if mode in ("A","S"):
            output, = sight.attempt((case,[mode],{},BATCH))
        else:
            output = actions.adaptive(sight,case,mode)
    for k in ("task","cell","mode","seed","image_sha256","room","frame_assets_sha256","initial_sha256",
              "estimate","path_sha256","assets_sha256","duration","events","event_s","metrics",
              "passed","stage","credited","checks","candidates"):
        require(k in old and k in output and study.compact(old[k])==study.compact(output[k]),
                "Different replay result in "+k)
    channels, saved = stream.store(old["duration"])
    return dict(telemetry=saved,tape=result["tape"],checked=stream.checked,
                path=output["path_sha256"],final=output["metrics"]["final_sha256"],
                phases=phases(channels,old,result))


def report(source, todo):
    meta,digest,rows = rolling_store.read_journal(OUT,BATCH,todo)
    require(meta["identity"]==identity(source),"Study identity changed")
    records = []
    for row in rows:
        _,old,previous = todo[row["id"]]
        local = row["telemetry"]
        path = OUT/local["file"]
        require(path.resolve()==path and path.parent==OUT and path.name==local["file"]
                and path.suffix==".npz", "Unexpected telemetry path")
        raw = path.read_bytes()
        require(study.digest(raw)==local["sha256"] and row["tape"]==previous["tape"]
                and row["checked"]==old["tape"]["frames"] and row["path"]==old["path_sha256"]
                and row["final"]==old["metrics"]["final_sha256"], "Changed action inputs")
        with np.load(io.BytesIO(raw),allow_pickle=False) as bundle:
            channels = dict(bundle)
        require(len(channels["q"])==local["samples"]==round(old["duration"]*200.)
                and row["phases"]==phases(channels,old,previous),"Different phase reconstruction")
        records.append(dict(id=row["id"],tape=row["tape"],samples=local["samples"],checked=row["checked"],
                            telemetry_sha256=local["sha256"],phases=row["phases"],
                            events_ms={k:alarm_clock.millis(old["event_s"] or {}, k)
                                       for k in ("collision","tip","traction")}))
    return dict(batch=BATCH,source=meta["commit"],fable=frozen.FABLE,records=records,
                rows_sha256=digest,files_sha256=meta["identity"]["files_sha256"],
                samples=sum(v["samples"] for v in records),checked=sum(v["checked"] for v in records),
                cpu_s=round(sum(r["cpu_s"] for r in rows),3),elapsed_s=round(sum(r["elapsed_s"] for r in rows),3),
                max_rss_kib=max(r["max_rss_kib"] for r in rows),**alarm_clock.summary(records))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("stage",choices=("prefix","run","resume","report"))
    stage = cli.parse_args().stage
    require(mj.__version__=="3.3.7" and os.environ.get("CUDA_VISIBLE_DEVICES")==""
            and len(os.sched_getaffinity(0))==1, "Use the native supervisor")
    source = frozen.activate()
    todo = jobs()
    if stage=="report":
        print(json.dumps(report(source,todo),indent=2,sort_keys=True,allow_nan=False))
        return
    if stage=="prefix":
        todo = dict(list(todo.items())[:2])
    study.checked_log(identity(source),stage=="resume",todo,run)


if __name__=="__main__":
    main()
