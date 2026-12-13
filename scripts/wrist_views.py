"""Matched, continuous demonstration of a limiting upper-hand wrist motion."""
import csv
import json
import math
import sys

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from robot.run import exact_case
from scripts.cloth_report import groups
from scripts.challenges import store

SHOTS=((10,"bpitch"),(17,"broll"))


def selected(g):
    rows=g["wristlimit"]+g["wristbevel"]
    first=max(rows,key=lambda r:max(a["requested_Nm"]/a["limit_Nm"]
                                for a in r["metrics"]["wrist_audit"]["axes"].values()))
    second=max((r for r in rows if r["initial"]["tool"]=="stick"),
               key=lambda r:max(a["applied"]["split"]["peak_Nm"]
                                for a in r["metrics"]["wrist_audit"]["axes"].values()))
    assert [(r["batch"],r["case"]) for r in (first,second)]==[("wristlimit",i) for i,_ in SHOTS]
    return [dict(exact_case(g["wristlimit"][i]),wrist_view=key) for i,key in SHOTS]


def verify_trace(item,axis):
    for tag,field in (("file","sha256"),("trace","trace_sha256")):
        assert hash_file(ROOT/item[tag])==item[field]
    with (ROOT/item["trace"]).open() as f:
        samples=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
    assert len(samples)==item["frames"]
    start=-.00025
    for i,r in enumerate(samples):
        assert abs(r["t"]-i/20.)<1.e-6 and r["t"]+1.e-7>=r["sample_s"]>start+1.e-7
        assert abs(r["installed"]-axis["limit_Nm"])<1.e-6
        assert abs(r["applied"]-min(r["installed"],r["request"]))<1.e-8
        assert r["applied"]==abs(r["signed_effort"]) and r["request"]==abs(r["signed_request"])
        assert abs(r["demand_60"]-r["request"]*.6/(axis["ratio"]*.9))<1.e-6
        start=r["t"]
    frame=round(item["inspect_s"]*20)
    r=samples[frame]
    assert max(q["request"] for q in samples)==r["request"]
    assert abs(axis["peak_s"]-r["sample_s"])<1.e-7
    assert abs(axis["requested_Nm"]-r["request"])<1.e-6
    assert abs(samples[-1]["clipped_ms"]-axis["clipped_ms"])<1.e-6


def validate(views,lookup,media=False):
    for j,(item,(idx,key)) in enumerate(zip(views,SHOTS,strict=True)):
        a,b=lookup[item["id"]],lookup[item["source"]]
        assert (a["batch"],a["case"],b["batch"],b["case"])==("wristfilm",j,"wristlimit",idx)
        assert exact_case(a)==dict(exact_case(b),wrist_view=key)
        for field in ("events","event_s","outcome","metrics","assets_sha256","retries","interventions"):
            assert a[field]==b[field],(field,a["id"])
        assert item["outcome"]==a["outcome"] and not item["replay"] and item["fps"]==20
        assert item["frames"]==round(item["seconds"]*20)
        assert abs(item["seconds"]-a["metrics"]["duration_s"])<=.051
        axis=b["metrics"]["wrist_audit"]["axes"][key]
        assert item["axis"]==key and item["inspect_s"]==math.ceil(20*axis["peak_s"]-1.e-7)/20
        if media:
            verify_trace(item,axis)


def inspect():
    g=groups("wristlimit wristfilm")
    records=[]
    for j,(i,key) in enumerate(SHOTS):
        src=g["wristlimit"][i]
        meta=json.loads((ROOT/f".local/clips/wristfilm-{j:04d}.json").read_text())
        peak=src["metrics"]["wrist_audit"]["axes"][key]["peak_s"]
        records.append(dict(meta,source=src["id"],outcome=g["wristfilm"][j]["outcome"],
                            axis=key,inspect_s=math.ceil(20*peak-1.e-7)/20))
    validate(records,{r["id"]:r for rows in g.values() for r in rows},media=True)
    atomic(ROOT/"evidence/wristfilm.json",json.dumps(records,sort_keys=True,indent=2)+"\n")


if __name__=="__main__":
    with Budget().reserve(3_000_000):
        if sys.argv[1:]==["inspect"]:
            inspect()
        else:
            store("wristfilm",dict(common={},cases=selected(groups("wristlimit wristbevel"))))
