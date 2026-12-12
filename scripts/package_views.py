"""Recordings selected from F30 and F32 development cases."""
import argparse
import csv
import json
import math

from robot.ledger import ROOT,records,hash_file
from robot.storage import Budget
from robot.run import exact_case
from scripts.challenges import store
from scripts.cloth_report import groups
from scripts.audit_precision import same_assets,original_metrics

SHOTS=(("packfirst",1,"Mop / yaw case at palm"),("packraise",1,"Mop / high yaw case"),
       ("packremote",1,"Mop / remote yaw clearance"),
       ("tipreach",14,"Unload / 18 mm tip"),("tipreach",0,"Unload / 10 mm tip"),
       ("jawcurrent",0,"Stick / full probe speed"),("jawwork",0,"Stick / low probe voltage"),
       ("jawplan",4,"Wet plate / transfer stopped"))


def selection():
    g=groups(" ".join(dict.fromkeys(x[0] for x in SHOTS)))
    rows=[g[b][i] for b,i,_ in SHOTS]
    assert [not r["events"] for r in rows]==[False,False,True,False,True,False,True,False]
    return dict(common={},cases=[dict(exact_case(r),source_id=r["id"],start_label=title)
                     for r,(_,_,title) in zip(rows,SHOTS,strict=True)])


WINDOWS=((5.,7.,9.),(5.,6.4,9.),(15.,17.8,20.),(55.,57.5,60.),
         (55.,57.45,60.),(2.,2.9,5.),(2.,3.9,5.),(57.,61.9,62.))


def validate(views,rows,media=False):
    assert len(views)==len(SHOTS)==len(WINDOWS)
    for i,item in enumerate(views):
        a,b=rows[item["id"]],rows[item["source"]]
        name,case,title=SHOTS[i]
        assert a["batch"]=="packfilm" and a["case"]==i
        assert b["batch"]==name and b["case"]==case
        assert exact_case(a)==dict(exact_case(b),source_id=b["id"],start_label=title)
        assert a["outcome"]==b["outcome"]==item["outcome"] and a["events"]==b["events"]
        assert original_metrics(a,b) and a["event_s"]==b["event_s"]
        assert same_assets(a,b)==item["assets"]
        assert item["mode"]==a["mode"] and item["revision"]==a["revision"]
        # Case 3 is a prior worker's actual rendered title. Preserve the
        # parent and the completed attempt in the manifest, with replay visible.
        if item["replay"]:
            assert i==3 and a["parent"]==item["screen_id"]
            p=rows[a["parent"]]
            assert p["outcome"]=="interrupted" and p["case"]==i
            assert p["batch"]==a["batch"] and p["revision"]==a["revision"]
        else:
            assert item["screen_id"]==a["id"] and i!=3
        start,t,end=item["in_s"],item["inspect_s"],item["out_s"]
        assert (start,t,end)==WINDOWS[i] and 0<=start<=t<end<=item["seconds"]
        assert item["fps"]==20 and item["frames"]==round(item["seconds"]*20)
        assert all(f"packfilm-{i:04d}." in item[k] for k in ("trace","file"))
        if media:
            for k,field in (("trace","trace_sha256"),("file","sha256")):
                assert hash_file(ROOT/item[k])==item[field]
            with (ROOT/item["trace"]).open() as f:
                trace=list(csv.DictReader(f))
            assert len(trace)==item["frames"]
            assert all(abs(float(r["t"])-j/20.)<1.e-7 for j,r in enumerate(trace))
            snap=trace[round(t*20)]
            assert all(math.isfinite(float(x)) for x in snap.values())
            if i in (3,4,7):
                assert float(snap["contacts"])==2.
            if i in (5,6):
                maximum=max(float(r["trigger"]) for r in trace[:94])
                assert float(snap["trigger"])==maximum
                assert 0.<=a["metrics"]["early_fast_mm"]-maximum<=.02


def publish():
    from imageio_ffmpeg import count_frames_and_secs
    views=[]
    table={r["id"]:r for n in {"packfilm"}|{s[0] for s in SHOTS} for r in records(batch=n)}
    for row,w in zip(groups("packfilm")["packfilm"],WINDOWS,strict=True):
        shot=ROOT/".local/clips"/f"packfilm-{row['case']:04d}.json"
        item=json.loads(shot.read_text())
        n,secs=count_frames_and_secs(str(ROOT/item["file"]))
        assert item["frames"]==n and abs(item["seconds"]-secs)<.051
        src=table[row["initial"]["source_id"]]
        item.update(screen_id=item["id"],id=row["id"],source=src["id"],assets=same_assets(row,src),
                    mode=row["mode"],outcome=row["outcome"],revision=row["revision"],
                    in_s=w[0],inspect_s=w[1],out_s=w[2])
        views.append(item)
    validate(views,table,media=True)
    (ROOT/"evidence/packfilm.json").write_text(json.dumps(views,indent=2)+"\n")
    print(sum(v["frames"] for v in views),"frames checked")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--inspect",action="store_true")
    if parser.parse_args().inspect:
        with Budget().reserve(10_000_000):
            publish()
    else:
        store("packfilm",selection())
