"""Check uncut native and two-way shell movies against matched physics attempts."""
import csv
import json
import math

import numpy as np

from robot.ledger import ROOT,hash_file,atomic,records
from robot.run import exact_case
from robot.storage import Budget

PAIRS=(
    ("loosefilm",0,"flexplane",1),
    ("joinfilm",0,"socklocal",1),
    ("joinmesh",1,"towelink",0),
    ("tipmesh",0,"towelink",1),
)
STACK=(("pileview",0,"pilelift",0),("pileview",1,"pilelift",1))
TARGET=ROOT/"evidence/contactfilm.json"


def motion(batch,case):
    row,=[r for r in records(batch=batch) if r["case"]==case and r["outcome"] in ("pass","fail")]
    return row


def phases(k):
    move=["Extend","Lower"] if k=="sock" else ["Set height","Extend"]
    return ["Stand by","Approach","Park",*move,"Align","Descend","Touch","Grip","Lift","Hold",
            "Lower cloth","Release","Withdraw","Settle"]


def check(r,src,item,media):
    m=r["metrics"]
    assert exact_case(r)==exact_case(src)
    for k in ("events","event_s","outcome","retries","interventions","metrics","assets_sha256"):
        assert r[k]==src[k],(r["id"],k)
    c=r["initial"]
    native=c["model"]=="laundry_contact"
    p=r["graphics"] if native else r["performance"]
    if not native:
        assert p["cuda_interval_ms"]>0 and c["device"]=="cuda:0"
    assert "NVIDIA" in p["renderer"] and p["renderer"]==item["renderer"] and p["peak_process_mib"]>0
    assert p["peak_temperature_c"]<85 and p["min_free_mib"]>=1280.
    n=math.ceil(m["time_s"]*20.-1.e-6)
    assert n==item["frames"] and item["seconds"]==n/20 and item["fps"]==20
    assert item["id"]==r["id"] and item["slow"]==1 and not item["replay"]
    if media:
        import imageio_ffmpeg as ff
        assert hash_file(ROOT/item["file"])==item["sha256"]
        assert hash_file(ROOT/item["trace"])==item["trace_sha256"]
        assert ff.count_frames_and_secs(str(ROOT/item["file"]))[0]==n
        with (ROOT/item["trace"]).open() as f:
            data=list(csv.DictReader(f))
        assert len(data)==n
        np.testing.assert_allclose([float(v["t"]) for v in data],np.arange(n)/20.,rtol=0.,atol=1.e-8)
        assert list(dict.fromkeys(v["phase"] for v in data))==phases(c["task"])
        assert all(v["article"]==c["task"] for v in data)
        assert all(np.isfinite(float(x)) for v in data for k,x in v.items() if k not in ("phase","article"))
    return dict(item,task=c["task"],tip="R2" if c.get("short_end") else "R8",
                local_pitch_mm=c.get("focus_mm",c["pitch"]*1000.),native=native,
                revision=r["revision"],source=src["id"],mode=r["mode"],initial=m["initial_sha256"],
                final=m["final_sha256"],room=m["room_sha256"],events=r["events"],outcome=r["outcome"])


def inspect(media=False,write=False,stack=False):
    expected=None if write else json.loads(TARGET.read_text())
    clips=[]
    pairs=PAIRS+STACK if stack else PAIRS
    for i,(b,x,k,y) in enumerate(pairs):
        item=json.loads((ROOT/f".local/clips/{b}-{x:04d}.json").read_text()) if write else expected[i]
        clips.append(check(motion(b,x),motion(k,y),item,media or write))
    assert len({r["id"] for r in clips})==len(clips)
    for i in range(0,len(pairs),2):
        assert clips[i]["room"]==clips[i+1]["room"]
        assert clips[i]["frames"]==clips[i+1]["frames"]
    if write:
        atomic(TARGET,json.dumps(clips,indent=2,sort_keys=True)+"\n")
    else:
        assert expected==clips
    return clips


if __name__=="__main__":
    import sys
    if "--register-pile" in sys.argv:
        from scripts.challenges import store
        store("pileview",dict(runtime="accelerated",common={},cases=[exact_case(motion(k,y)) for _,_,k,y in STACK]))
        sys.exit(0)
    with Budget().reserve(20_000_000):
        for row in inspect(True,True,"--pile" in sys.argv):
            print(row["source"],row["id"],row["frames"],row["outcome"])
