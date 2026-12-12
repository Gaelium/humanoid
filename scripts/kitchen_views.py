"""Retain registered pre-motion veto and originals with illustrative-flow contamination."""
import json
import numpy as np
import imageio_ffmpeg as ff

from robot import counter,depth,register
from robot.ledger import ROOT,atomic,digest,hash_file
from robot.run import exact_case
from robot.storage import Budget
from scripts.cloth_report import groups,plt,style,E


def changes(a,b,key=""):
    if isinstance(a,dict) and isinstance(b,dict) and a.keys()==b.keys():
        return [k for field in a for k in changes(a[field],b[field],(key+"."+field).strip("."))]
    return [] if a==b else [key]


def basin():
    g=groups("basinfilm washcheck washfault basinredo basinplain")
    index={r["id"]:r for rows in g.values() for r in rows}
    result=[]
    for i,record in enumerate(g["basinfilm"]):
        meta=json.loads((ROOT/f".local/clips/basinfilm-{i:04d}.json").read_text())
        assert meta["id"]==record["id"] and not meta["replay"]
        assert hash_file(ROOT/meta["file"])==meta["sha256"] and hash_file(ROOT/meta["trace"])==meta["trace_sha256"]
        video=ff.read_frames(str(ROOT/meta["file"]))
        assert next(video)["size"]==(1280,720) and sum(1 for _ in video)==meta["frames"]
        source=index[record["initial"]["source_id"]]
        fixed,plain=g["basinredo"][i],g["basinplain"][i]
        different=changes(record["metrics"],source["metrics"])
        assert different==(["end.frame_sha256"] if i else [])
        assert record["events"]==source["events"]==plain["events"]==fixed["events"]
        assert plain["metrics"]==fixed["metrics"]
        assert all(r["assets_sha256"]==source["assets_sha256"] for r in (record,plain,fixed))
        assert dict(exact_case(source),source_id=source["id"])==exact_case(record)
        assert exact_case(plain)==exact_case(fixed)==dict(exact_case(source),initial_source=source["id"])
        result.append(dict(meta,outcome=record["outcome"],source=source["id"],changed=different,
                           corrected_film=fixed["id"],corrected_control=plain["id"]))
    return result


def veto():
    r=groups("counterfault")["counterfault"][1]
    c=exact_case(r)
    _,m,v,xml,*_=counter.build(c)
    assert digest(xml.encode())==r["assets_sha256"]
    cam=depth.Synthetic(register.COUNTER,c["seed"])
    frames=[]
    reasons=[]
    for j in range(2):
        z=cam.read(m,v)
        frames.append(z)
        try:
            register.worktop(cam.cam.cloud(z),height=c["height"],depth=c["depth"])
        except register.Missing as err:
            reasons.append(str(err))
    assert reasons==r["metrics"]["start_faults"]==["additional obstacle"]*2
    assert r["event_s"]["unregistered"]==0.
    style()
    fig,axes=plt.subplots(1,2,figsize=(10,4.6))
    fig.subplots_adjust(left=.02,right=.9,wspace=.035,bottom=.15,top=.8)
    for i,(a,z) in enumerate(zip(axes,frames)):
        im=a.imshow(np.ma.masked_where((z<=0.)|~np.isfinite(z),.001*z),vmin=.80,vmax=1.62,cmap="viridis")
        a.set_axis_off()
        a.set_title("Initial view" if not i else "Second view")
    fig.colorbar(im,ax=axes,aspect=24,pad=.015,label="Simulated depth (m)")
    fig.text(.02,.92,"Additional obstacle    /    command inhibited before motion",size=15,weight="bold")
    fig.text(.02,.05,"SIMULATION    /    Regenerated depth    /    "+r["id"]+"    /    0.00 s")
    path=ROOT/".local/clips/counterfault-0001.png"
    fig.savefig(path,dpi=145)
    plt.close(fig)
    return dict(id=r["id"],replay=True,file=str(path.relative_to(ROOT)),sha256=hash_file(path),
                faults=reasons,depth_sha256=[digest(z.tobytes()) for z in frames])


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        report=dict(veto=veto(),basin=basin())
        atomic(E/"kitchen-views.json",json.dumps(report,indent=2)+"\n")
