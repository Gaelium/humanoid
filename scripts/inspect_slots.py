"""Select paired cloth captures from frozen inputs and verify their endpoints."""
import json
import numpy as np

from robot.ledger import records,ROOT,atomic,hash_file
from robot.run import exact_case
from robot.storage import Budget
from scripts.challenges import store


def select():
    chosen=[]
    for name,i in (("slotmesh",14),("slotmesh",19),("lips",8),("capacity",0)):
        r,=[r for r in records(batch=name) if r["case"]==i and r["outcome"] in ("pass","fail")]
        c=exact_case(r)
        chosen.append(dict(c,slow=5,repeat_of=r["id"],start_label=("18 mm overhang" if c.get("end") else
            "90 mm overhang")+"  /  "+("200 g" if c["density"]>1 else "52.6 g")))
    store("slotfilm",dict(runtime="accelerated",common={},cases=chosen))


def compare(row):
    import imageio_ffmpeg as ff
    ident=row["initial"]["repeat_of"]
    match,=[r for r in records(batch=ident.split("-")[0]) if r["id"]==ident]
    inputs=exact_case(row)
    for key in ("slow","repeat_of","start_label"):
        del inputs[key]
    assert inputs==exact_case(match) and row["assets_sha256"]==match["assets_sha256"]
    a,b=match["metrics"],row["metrics"]
    meta=json.loads((ROOT/f".local/clips/slotfilm-{row['case']:04d}.json").read_text())
    assert meta["id"]==row["id"] and not meta["replay"]
    assert hash_file(ROOT/meta["file"])==meta["sha256"] and hash_file(ROOT/meta["trace"])==meta["trace_sha256"]
    reader=ff.read_frames(str(ROOT/meta["file"]))
    assert next(reader)["size"]==(1280,720) and sum(1 for _ in reader)==meta["frames"]==100
    assert meta["slow"]==5 and meta["fps"]==20 and "NVIDIA" in meta["renderer"]
    delta=max(abs(np.subtract(a[key],b[key])).max() for key in ("leading_mm","edge_mm","support_mm"))
    strain=100*abs(a["strain"]-b["strain"])
    meta.update(outcome=row["outcome"],same_flags=(row["events"]==match["events"]),repeat_of=ident,
                exact=(a==b),max_delta_mm=float(delta),strain_delta_pp=strain)
    meta["within"]=bool(meta["same_flags"] and delta<=.1 and strain<=.1)
    return meta


def inspect():
    items=[compare(r) for r in records(batch="slotfilm") if r["outcome"] in ("pass","fail")]
    assert len(items)==4
    atomic(ROOT/"evidence/slotfilm.json",json.dumps(items,indent=2)+"\n")
    print([(m["id"],m["exact"],m["within"],m["max_delta_mm"]) for m in items])


if __name__=="__main__":
    import sys
    with Budget().reserve(5_000_000):
        (select if sys.argv[1]=="select" else inspect)()
