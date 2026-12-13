"""F38f. Record paired 4.1.0 valve motions under monitored EGL and check interval maxima."""
import csv
import json
import math
import sys

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from robot.run import exact_case
from scripts.valve_timing import choose,register
from scripts.cloth_report import groups

INPUTS="drivesink valvelead"
CASE=158


def take(r):
    c=exact_case(r)
    assert c["wrist_case"]==CASE and c["mode"]=="M" and c["series"]["plant"]=="m1"
    assert c["cutback"]==.014 and c["wrist_clock"]["period"]==.005
    return dict(c,voltage_view="apitch",
                start_label=f"Assisted wash / M1 / valve lead {1000*c.get('valve_lead',0):.0f} ms")


def select(g):
    t=choose(g["valvelead"])
    def one(name,lead):
        rows=[r for r in g[name] if r["initial"]["wrist_case"]==CASE and
              r["initial"].get("valve_lead",0.)==lead]
        assert len(rows)==1
        return rows[0]
    pair=one("drivesink",0.),one("valvelead",t)
    assert pair[0]["events"]==["wrist_voltage"] and pair[1]["events"]==[]
    return pair


def verify_trace(item,axis):
    for k,tag in (("file","sha256"),("trace","trace_sha256")):
        assert hash_file(ROOT/item[k])==item[tag]
    with (ROOT/item["trace"]).open() as f:
        samples=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
    assert len(samples)==item["frames"]
    previous=-.00025
    clipped=0.
    for i,r in enumerate(samples):
        assert abs(r["t"]-i/20.)<1.e-6 and previous+1.e-7<r["peak_s"]<=r["t"]+1.e-7
        assert abs(r["held_pct"]-min(r["request_pct"],79.))<1.e-8
        assert clipped<=r["clip_ms"]<=clipped+50.000001
        assert (r["clip_ms"]>clipped)==(r["request_pct"]>79.+1.e-6)
        previous,clipped=r["t"],r["clip_ms"]
    r=max(samples,key=lambda x:x["request_pct"])
    assert abs(r["request_pct"]*.01-axis["peak_command"])<1.e-7
    assert abs(r["peak_s"]-axis["peak_s"])<1.e-7
    assert abs(r["t"]-item["inspect_s"])<1.e-7
    assert abs(clipped-axis["clipped_ms"])<1.e-7


def validate(views,lookup,media=False):
    controls={name:sorted((r for r in lookup.values() if r["batch"]==name and
               r["outcome"] in ("pass","fail")),key=lambda r:r["case"]) for name in INPUTS.split()}
    for i,(item,b) in enumerate(zip(views,select(controls),strict=True)):
        a=lookup[item["id"]]
        assert (a["batch"],a["case"],item["source"])==("valvefilm",i,b["id"])
        assert exact_case(a)==take(b) and "MuJoCo-4.1.0" in a["environment"]==b["environment"]
        for k in ("events","event_s","interventions","retries","outcome","metrics","assets_sha256"):
            assert a[k]==b[k],(k,a["id"])
        assert item["outcome"]==a["outcome"] and item["fps"]==20 and not item["replay"]
        assert item["frames"]==round(item["seconds"]*20)
        assert 0.<=item["seconds"]-a["metrics"]["duration_s"]<.050001
        v=a["graphics"]
        assert v["samples"]==item["frames"] and v["peak_process_mib"]>0
        assert "NVIDIA" in v["renderer"]==item["renderer"]
        assert v["min_free_mib"]>=1280. and v["peak_temperature_c"]<85
        axis=b["metrics"]["wrist_pwm"]["axes"]["apitch"]
        assert item["inspect_s"]==math.ceil(20*axis["peak_s"]-1.e-7)/20
        if media:
            verify_trace(item,axis)


def inspect():
    g=groups(INPUTS+" valvefilm")
    items=[]
    for i,b in enumerate(select(g)):
        meta=json.loads((ROOT/f".local/clips/valvefilm-{i:04d}.json").read_text())
        t=b["metrics"]["wrist_pwm"]["axes"]["apitch"]["peak_s"]
        items.append(dict(meta,source=b["id"],outcome=b["outcome"],inspect_s=math.ceil(20*t-1.e-7)/20))
    validate(items,{r["id"]:r for rows in g.values() for r in rows},True)
    atomic(ROOT/"evidence/valvefilm.json",json.dumps(items,sort_keys=True,indent=2)+"\n")


if __name__=="__main__":
    with Budget().reserve(3_000_000):
        if sys.argv[1:]==["inspect"]:
            inspect()
        else:
            register("valvefilm",[take(r) for r in select(groups(INPUTS))])
