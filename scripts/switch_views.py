"""F38t. Repeated live render of the F38r eight-kilohertz control and candidate."""
import csv
import json
import sys
import numpy as np

from robot.ledger import ROOT,atomic,hash_file
from robot.run import exact_case
from robot.park_view import START,END,EVERY
from robot.stand import Stand
from robot.storage import Budget
from scripts.challenges import store
from scripts.park_request import choose,controls,max_button
from scripts.cloth_report import groups

INPUTS="pressedge parkload switchfilm"


def select(g):
    controls(g)
    rows=g["parkload"]
    load=choose(rows)
    old=max(rows[:8],key=max_button)
    assert old["initial"]["dt"]==.000125 and old["initial"]["matched_case"]==196
    new=next(r for r in rows if r["initial"]==dict(old["initial"],park_request=load))
    assert [r["case"] for r in (old,new)]==[4,12]
    for view in ("detail","full"):
        for r in (old,new):
            yield r,dict(exact_case(r),switch_view=view,slow=10 if view=="detail" else 1)


def inspect(g,media=False,write=False):
    items=[]
    for i,((source,c),r) in enumerate(zip(select(g),g["switchfilm"],strict=True)):
        assert exact_case(r)==c
        for key in ("metrics","assets_sha256","events","event_s","outcome","retries"):
            assert source[key]==r[key],(i,key)
        recorded=r["graphics"]
        assert "NVIDIA" in recorded["renderer"] and recorded["peak_process_mib"]>0.
        assert recorded["peak_temperature_c"]<85 and recorded["min_free_mib"]>=1280.
        path=ROOT/f".local/clips/switchfilm-{i:04d}.json"
        if write:
            meta=json.loads(path.read_text())
        else:
            meta=json.loads((ROOT/"evidence/switchfilm.json").read_text())[i]
        stand=Stand(c)
        t0=stand.release
        close=c["slow"]==10
        n=(END-START)//EVERY if close else int(np.ceil(stand.duration*20.))
        guard=(170-START)//EVERY
        assert meta["id"]==r["id"] and meta["fps"]==20 and not meta["replay"]
        assert meta["slow"]==c["slow"] and meta["frames"]==n==recorded["samples"]
        assert meta["renderer"]==recorded["renderer"] and meta["seconds"]==n/20.
        check=dict(source=source["id"],outcome=r["outcome"],release_s=t0,view=c["switch_view"],
                   guard_frame=guard if close else None,guard_video_s=guard/20. if close else None,
                   parked_N=c["park_request"],residual_mm=r["metrics"]["late_fast_mm"])
        if not write:
            assert all(meta[k]==v for k,v in check.items())
        if media or write:
            for key,field in (("file","sha256"),("trace","trace_sha256")):
                assert hash_file(ROOT/meta[key])==meta[field]
            with (ROOT/meta["trace"]).open() as f:
                frames=list(csv.DictReader(f))
            assert len(frames)==n
            times=np.array([float(x["t"]) for x in frames])
            if close:
                offsets=np.array([float(x["offset_ms"]) for x in frames])
                np.testing.assert_array_equal(offsets,np.arange(START,END,EVERY))
                np.testing.assert_allclose(times,t0+.001*offsets,atol=1.e-8,rtol=0.)
                assert float(frames[guard]["end_ms"])==170.125
                assert abs(float(frames[guard]["trigger"])-check["residual_mm"])<1.e-6
                values=np.array([[float(y[k]) for k in ("end_ms","close_N","spring_N","trigger")] for y in frames])
                assert offsets[values[:,1]<0.][0]==25.
                cross=np.array(r["metrics"]["separation"]["series"])[::2][:,[0,1,8,13]]
                cross[:,1:3]*=-1
                np.testing.assert_allclose(values[(offsets>=-10)&(offsets<=240)],cross,atol=1.e-6,rtol=0.)
            else:
                np.testing.assert_allclose(times,np.arange(n)*.05,atol=1.e-8,rtol=0.)
        items.append(dict(meta,**check))
    if write:
        atomic(ROOT/"evidence/switchfilm.json",json.dumps(items,indent=2,sort_keys=True)+"\n")
    return items


if __name__=="__main__":
    if sys.argv[1:]==["inspect"]:
        with Budget().reserve(8_000_000):
            for it in inspect(groups(INPUTS),write=True):
                print(it["id"],it["view"],it["frames"],it["residual_mm"])
    else:
        assert len(sys.argv)==1
        store("switchfilm",dict(common={},cases=[c for _,c in select(groups("pressedge parkload"))]))
