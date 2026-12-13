"""Fixed event-based selection and replay metric audit for the free-table tests."""
import json
import sys
import imageio_ffmpeg as ff

from robot.ledger import ROOT,atomic,hash_file
from robot.storage import Budget
from robot.run import exact_case
from scripts.grasp_trials import save
from scripts.inspect_grips import entries,copies


def select():
    a=entries("barehalf")
    b=entries("barefeed")
    save("barefilm",{},copies([a[0],a[5],b[1],b[3],b[9]]))


def place():
    a=entries("bareplace")
    save("placefilm",{},copies([a[14],entries("barerate")[0],a[8]]))


def compare(a,b):
    m,n=a["metrics"],b["metrics"]
    delta=lambda k:abs(m[k]-n[k])
    same=a["events"]==b["events"]
    if a["batch"] in ("spreadfilm","stackfilm","stackmotor"):
        drift=max(abs(x-y) for x,y in zip(m["tracking_mm"],n["tracking_mm"],strict=True))
        out=dict(same_flags=same,exact=m==n,drift_mm=drift,jaw_N=delta("peak_jaw_N"))
        if a["batch"]=="spreadfilm":
            out.update(drop_pp=100*abs(m["drop"]["coverage"]-n["drop"]["coverage"]),
                       projection_pp=100*delta("projection"),height_mm=delta("height_mm"),
                       span_mm=max(delta("hem_span_mm"),delta("far_span_mm")))
            out["within"]=(same and max(out["drop_pp"],out["projection_pp"])<=2.
                           and max(out["span_mm"],out["height_mm"])<=5. and drift<=2.
                           and out["jaw_N"]<=.2*n["peak_jaw_N"])
        else:
            out.update(center_mm=delta("center_mm"),lower_mm=delta("lower_drift_mm"),
                       p90_mm=delta("p90_mm"),lift_mm=delta("hold_min_mm"),
                       overlap_pp=100*delta("overlap"),order_pp=100*delta("ordered"))
            out["within"]=(same and all(out[k]<=5. for k in
                           ("center_mm","lower_mm","p90_mm","lift_mm","overlap_pp","order_pp"))
                           and drift<=2. and out["jaw_N"]<=max(.5,.2*n["peak_jaw_N"]))
        return out
    out=dict(same_flags=same,exact=m==n,fold_mm=delta("fold_mm"),p90_mm=delta("p90_mm"),
                far_mm=delta("stationary_mm"),projection_pp=100*delta("projection"),
                above_pp=100*delta("above"),jaw_N=delta("peak_jaw_N"),
                within=same and max(delta(k) for k in ("fold_mm","p90_mm","stationary_mm"))<=2.
                       and delta("projection")<=.01 and delta("above")<=.05 and delta("peak_jaw_N")<=.2*n["peak_jaw_N"])


    if a["batch"]=="placefilm":
        speed=lambda data:data["pair_speed_m_s"]>.040
        out.update(same_alignment=m["useful_alignment"]==n["useful_alignment"],
                   same_speed=speed(m)==speed(n),peak_speed_mm_s=1000*delta("pair_speed_m_s"))
        out["within"] &= out["same_alignment"] and out["same_speed"]
    return out


def inspect(name):
    catalog=[]
    for i,r in sorted(entries(name).items()):
        inputs=exact_case(r)
        src=inputs.pop("repeat_of")
        p=next(s for s in entries(src.split("-")[0]).values() if s["id"]==src)
        assert inputs==exact_case(p) and p["assets_sha256"]==r["assets_sha256"]
        view=json.loads((ROOT/f".local/clips/{name}-{i:04d}.json").read_text())
        assert view["id"]==r["id"] and not view["replay"]
        assert hash_file(ROOT/view["trace"])==view["trace_sha256"]
        assert hash_file(ROOT/view["file"])==view["sha256"]
        stream=ff.read_frames(str(ROOT/view["file"]))
        assert next(stream)["size"]==(1280,720)
        assert view["fps"]==20 and view["slow"]==1 and "NVIDIA" in view["renderer"]
        assert sum(1 for _ in stream)==view["frames"]
        assert 0<=view["frames"]/20-r["metrics"]["duration_s"]<.0500001
        view.update(outcome=r["outcome"],repeat_of=p["id"],**compare(r,p))
        catalog.append(view)
        print(r["id"],r["events"],view["within"],view.get("fold_mm",view.get("drift_mm")))
    assert len(catalog)==len(json.loads((ROOT/f"scenes/{name}.json").read_text())["cases"])
    atomic(ROOT/f"evidence/{name}.json",json.dumps(catalog,indent=2)+"\n")


if __name__=="__main__":
    with Budget().reserve(8_000_000):
        if sys.argv[1] in ("select","place"):
            (select if sys.argv[1]=="select" else place)()
        else:
            inspect(sys.argv[1])
