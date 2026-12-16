"""Factor trigger timing and distal targets with the original response instrumentation."""
import argparse
import json
import os
from types import SimpleNamespace
from unittest.mock import patch

import mujoco as mj
import numpy as np

from cx import frozen,replay
from . import drive_alarm, drive_study as digital, relief, response, response_study as first
from . import rolling_store, study
from .rolling_store import require

BATCH = "cxbrake03"
OUT = study.SCRATCH/BATCH
FILES = (*first.FILES,"cxbrake02.json","relief.py","relief_study.py","relief_protocol.md")


def origin(source):
    prior,inputs = first.origin(source)
    report = first.report(prior,inputs)
    directory = study.ROOT/"cxsense"
    require(report==json.loads((directory/"cxbrake02.json").read_bytes())
            and not any(report["advance"].values()),"Require matched original holds")
    _,digest,rows = rolling_store.read_journal(first.OUT,first.BATCH,inputs)
    require(digest==report["rows_sha256"],"Different prior receipt")
    historical = {r["id"]:r for r in rows}
    decisions = json.loads((directory/"cxwheel04.json").read_bytes())
    methods = {r["id"]:r["methods"] for r in decisions["records"]}
    todo = {}
    for request in first.CASES:
        for mode in "AS":
            key = request+"/"+mode
            control = key+("/Original" if mode=="A" else "/Settle")
            case,old,evidence,_,_ = inputs[control]
            for detector,policy in relief.VARIANTS if mode=="A" else (("Slow","Proximal"),):
                alarm = methods[key][detector]["alarm_ms"]
                require((alarm is None)==(mode=="S"),"Different registered alarm")
                todo[key+"/"+detector+"/"+policy] = case,old,evidence,alarm,policy,detector
    files = [(directory/name).resolve() for name in FILES]
    identity = study.identity(BATCH,dict(holds=digest,fable=frozen.FABLE,
                                         digital=prior["spec"]["digital"],source=source),files)
    return identity,todo,historical,report["records"]


def run(case,old,evidence,alarm,policy,detector):
    # Replace only the two explicitly chosen classes and the new private output root.
    # Keep the prior scoring, image and trajectory checks byte-for-byte unchanged.
    methods = SimpleNamespace(Request=response.Request,
                              Remote={"Settle":response.Remote,"Proximal":relief.Proximal}[policy],
                              Event={"Braked":response.Event,"Slow":relief.Slow}[detector])
    with patch.object(first,"response",methods),patch.object(first,"OUT",OUT), \
            patch.object(first,"BATCH",BATCH):
        return first.run(case,old,evidence,alarm,policy)


def compare_prefix(row,source,old,evidence,alarm,detector):
    prior = digital.telemetry(first.OUT,source["record"])
    now = digital.telemetry(OUT,row["record"])
    inputs = digital.telemetry(digital.OUT,evidence)
    n = len(now["q"])
    tick = row["alarm"]
    require(row["duration"]==old["duration"] and n==len(inputs["q"])==round(row["duration"]*200)
            and row["path"]==old["path_sha256"] and row["metrics"]["initial_sha256"]==
            source["metrics"]["initial_sha256"] and (tick is None)==(row["changed"] is None)
            and (None if tick is None else tick*5)==alarm and set(now)==set(prior)
            and all(x.shape==prior[k].shape and np.isfinite(x).all() for k,x in now.items())
            and np.array_equal(now["ids"],prior["ids"]) and np.array_equal(now["loss"],prior["loss"]),
            "Mismatch in motion, onset, assets, loss, telemetry or duration")
    delay = response.delivery(prior["u"],now["u"],tick,row["changed"])
    end = n if delay is None else tick+delay//5
    require(all(np.array_equal(now[k][:end],prior[k][:end]) for k in ("q","applied","forces")),
            "Different motion before delivery")
    timing = drive_alarm.observe(now["q"],now["u"][:,now["ids"]],
                                 *(inputs[k] for k in ("step","kp","peak","kd","velocity")))[0]
    require(timing[detector]==alarm,"Replayed digital decision differs")
    a,b = replay.unpack(first.OUT,source),replay.unpack(OUT,row)
    checked = (end+9)//10
    require(len(a["t"])==(n+9)//10 and np.array_equal(a["t"],b["t"])
            and np.array_equal(now["applied"][::10],b["ctrl"])
            and all(np.array_equal(a[k][:checked],b[k][:checked])
                    for k in ("phase","qpos","qvel","ctrl","item")),"Unmatched motion tape")
    contacts = drive_alarm.contacts(now["forces"][:,0]>0)
    if tick is None:
        require(row["credited"]==1 and row["metrics"]==source["metrics"] and not row["events"]
                and not row["event_s"],"Sentinel changed")
        loads = None
    else:
        require(contacts["first"] is not None and tick*5>=contacts["first"]
                and not row["credited"],"Premature trigger or credited hold")
        loads = relief.loads(now["forces"],contacts["first"]//5)
    return dict(id=row["id"],samples=n,alarm_ms=alarm,delivery_ms=delay,matched_ticks=end,
                frames=len(b["t"]),checked_frames=checked,metrics=row["metrics"],events=row["events"],
                event_s=row["event_s"],contacts_ms=contacts,credited=row["credited"],loads=loads,
                trace_sha256=row["record"]["sha256"],tape_sha256=row["tape"]["sha256"],
                path=row["path"],prior_tape_sha256=source["tape"]["sha256"])


def controls(historical,prior):
    data = {}
    for key,r in prior.items():
        if "/A/" not in key:
            continue
        forces = digital.telemetry(first.OUT,historical[key]["record"])["forces"]
        contact = drive_alarm.contacts(forces[:,0]>0)
        require(contact==r["contacts_ms"],"Different control contact")
        data[key] = dict(r,loads=relief.loads(forces,contact["first"]//5))
    return data


def plate_check(rows,historical):
    # At the same alarm time both triggers must send identical responses.
    prefix = "plate/room/A/"
    for policy in ("Settle","Proximal"):
        if policy=="Settle":
            a,folder = historical[prefix+policy],first.OUT
        else:
            a,folder = rows[prefix+"Braked/"+policy],OUT
        b = rows[prefix+"Slow/"+policy]
        x = digital.telemetry(folder,a["record"])
        y = digital.telemetry(OUT,b["record"])
        require(set(x)==set(y) and all(np.array_equal(x[k],y[k]) for k in x)
                and all(a[k]==b[k] for k in ("alarm","changed","metrics","events","event_s","path","credited")),
                "Different result at identical trigger time")


def score(records,baseline):
    comparisons = {}
    eligible = {}
    for rule,policy in (("Braked","Freeze"),("Braked","Settle"),*relief.VARIANTS):
        label = rule+"/"+policy
        passed = True
        for case in first.CASES:
            prefix = case+"/A/"
            base = baseline[prefix+"Original"]
            row = (records[prefix+label] if (rule,policy) in relief.VARIANTS else baseline[prefix+policy])
            comparison = relief.compare(base,row)
            comparisons[prefix+label] = comparison
            passed &= comparison["eligible"]
        eligible[label] = passed
    return comparisons,eligible


def report(identity,todo,historical,prior):
    meta,digest,records = rolling_store.read_journal(OUT,BATCH,todo)
    require(meta["identity"]==identity and len(records)==8,"Wrong intervention set")
    rows = {row["id"]:row for row in records}
    plate_check(rows,historical)
    data = {}
    for key,r in rows.items():
        _,old,evidence,alarm,_,rule = todo[key]
        base = key.rsplit("/",2)[0]+("/Settle" if alarm is None else "/Original")
        data[key] = compare_prefix(r,historical[base],old,evidence,alarm,rule)
    baseline = controls(historical,prior)
    comparisons,advance = score(data,baseline)
    return dict(batch=BATCH,source=meta["commit"],files_sha256=identity["files_sha256"],
                rows_sha256=digest,prior=identity["spec"],records=data,controls=baseline,
                comparisons=comparisons,advance=advance,matched_plate=True,
                cpu_s=sum(r["cpu_s"] for r in records),elapsed_s=sum(r["elapsed_s"] for r in records),
                max_rss_kib=max(r["max_rss_kib"] for r in records))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage",choices=("check","run","resume","report"))
    stage = parser.parse_args().stage
    require(mj.__version__=="3.3.7" and os.environ.get("CUDA_VISIBLE_DEVICES")==""
            and len(os.sched_getaffinity(0))==1,"Use the native light guard")
    identity,todo,historical,prior = origin(frozen.activate())
    if stage=="check":
        previous = controls(historical,prior)
        print(json.dumps(dict(count=len(todo),references=len(previous),
                              source_sha256=identity["files_sha256"],
                              previous=identity["spec"]["holds"]),sort_keys=True))
        return
    if stage=="report":
        print(json.dumps(report(identity,todo,historical,prior),sort_keys=True,allow_nan=False,indent=2))
        return
    study.checked_log(identity,stage=="resume",todo,run)


if __name__=="__main__":
    main()
