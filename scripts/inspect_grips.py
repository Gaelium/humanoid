"""Record paired views of isolated grippers and quantify their repeat differences."""
import json
import numpy as np
from robot.ledger import records,ROOT,atomic,hash_file
from robot.run import exact_case
from robot.storage import Budget
from scripts.grasp_trials import save


def entries(name):
    return {r["case"]:r for r in records(batch=name) if r["outcome"] in ("pass","fail")}


def copies(rows):
    return [dict(exact_case(r),repeat_of=r["id"]) for r in rows]


def select():
    rows=entries("pinchedge")
    save("edgefilm",{},copies([rows[i] for i in (4,5,6,20,21,22)]))


def difference(a,b):
    rise=max(abs(a["metrics"][k]-b["metrics"][k]) for k in ("peak_mm","hold_min_mm"))
    clearance=max(abs(a["metrics"][k]-b["metrics"][k]) for k in ("release_mm","table_mm","fingers_mm"))
    force=max(abs(np.subtract(a["metrics"]["top_force_max_N"],b["metrics"]["top_force_max_N"])))
    patch=[r["metrics"]["slide_mm"] for r in (a,b)]
    slide=None if None in patch else abs(patch[0]-patch[1])
    strain=abs(a["metrics"]["strain"]-b["metrics"]["strain"])*100
    same=a["events"]==b["events"]
    return dict(exact=a["metrics"]==b["metrics"],same_flags=same,rise_mm=rise,clearance_mm=clearance,
                force_N=float(force),slide_mm=slide,strain_pp=strain,within=same and rise<=.25 and strain<=.5)


def inspect(name):
    import imageio_ffmpeg as ff
    items=[]
    for i,r in sorted(entries(name).items()):
        inputs=exact_case(r)
        ident=inputs.pop("repeat_of")
        other,=[v for v in entries(ident.split("-")[0]).values() if v["id"]==ident]
        assert inputs==exact_case(other) and r["assets_sha256"]==other["assets_sha256"]
        meta=json.loads((ROOT/f".local/clips/{name}-{i:04d}.json").read_text())
        assert meta["id"]==r["id"] and not meta["replay"]
        assert hash_file(ROOT/meta["file"])==meta["sha256"] and hash_file(ROOT/meta["trace"])==meta["trace_sha256"]
        reader=ff.read_frames(str(ROOT/meta["file"]))
        assert next(reader)["size"]==(1280,720) and sum(1 for _ in reader)==meta["frames"]
        assert meta["slow"]==1 and meta["fps"]==20 and "NVIDIA" in meta["renderer"]
        assert meta["frames"]==round(20*inputs.get("duration",5.6))
        meta.update(outcome=r["outcome"],repeat_of=ident,**difference(r,other))
        items.append(meta)
    assert items and len(items)==len(json.loads((ROOT/"scenes"/(name+".json")).read_text())["cases"])
    atomic(ROOT/"evidence"/(name+".json"),json.dumps(items,indent=2)+"\n")
    for m in items:
        print(m["id"],m["same_flags"],m["within"],m["rise_mm"],m["strain_pp"])


if __name__=="__main__":
    import sys
    with Budget().reserve(5_000_000):
        for op in sys.argv[1:]:
            select() if op=="select" else inspect(op)
