"""F36s. Three complete films. Annotate the receiver displacement from saved motion."""
from contextlib import closing
import csv
from functools import lru_cache
import json
from pathlib import Path

from PIL import Image,ImageDraw
import imageio_ffmpeg as ff
import numpy as np

from robot.film import font,WHITE,TEAL,GREY,NAVY,AMBER
from robot.ledger import ROOT,atomic,hash_file
from robot.storage import Budget
from scripts.cloth_report import E,groups,device_report,sources
from scripts.reel import SIZE,FPS,card
from scripts.fold_views import compare
from scripts.hands_report import observe

INPUTS="twohands stackmotor"
END=E/"stackmotor.json"
OUT=ROOT/".local/center-stack.mp4"
EXTRA=80
DIMS=(SIZE[0],SIZE[1]+EXTRA)
HOLD=5
TEXT=(
    ("A neat stack can still fail",
     "Two flat pieces start 190 mm apart. Both hands follow a known path. The directly guided fingers reach 43.39 mm/s. The test limit is 40."),
    ("First powered drive",
     "The springs and slides now move under motor torque. Watch both forces and the lowest part of the moving sheet. The final center offset is 0.14 mm."),
    ("Second powered drive",
     "Keep the wrist path and change the motor model. Watch for motion of the orange receiver. Open, withdraw and wait for the sheets to settle."))
END_CARD=("What this test establishes",
          "Both powered repeats clear this prepared stack. Neither repeats the earlier motion exactly. Mesh sensitivity and performance on already folded laundry remain open.",
          "Flat sheets   /   No pile separation   /   No physical test")


def inspect(r,item):
    for key,digest in (("trace","trace_sha256"),("file","sha256")):
        assert hash_file(ROOT/item[key])==item[digest]
    with (ROOT/item["trace"]).open() as data:
        samples=list(csv.DictReader(data))
    assert len(samples)==item["frames"]
    for i,p in enumerate(samples):
        assert set(p)=={"t","first","second","gap","delta"}
        assert np.isfinite([float(x) for x in p.values()]).all()
        assert abs(float(p["t"])-i/FPS)<1.e-7
    assert abs(float(samples[-1]["delta"])-r["metrics"]["center_mm"])<.01
    assert float(samples[-1]["first"])==float(samples[-1]["second"])==0.
    with closing(ff.read_frames(str(ROOT/item["file"]),input_params=["-threads","1"])) as raw:
        info=next(raw)
        assert info["size"]==SIZE and info["fps"]==FPS and sum(1 for _ in raw)==item["frames"]


def details(r,b):
    m=r["metrics"]
    x,_=observe(r)
    assert b["initial"]==r["initial"] and r["assets_sha256"]==b["assets_sha256"]
    assert r["mode"]=="M" and not (r["interventions"] or r["retries"])
    assert len(m["curve"])==148 and m["curve"][-1][0]==14.78
    np.testing.assert_allclose([line[0] for line in m["curve"][:-1]],np.arange(1,148)/10.)
    assert max(line[7] for line in m["curve"])<=m["lower_drift_mm"]
    assert m["lower_force_N"]==0. and m["end_force_N"]==0.
    assert m["ordered"]==1.
    return dict(outcome=r["outcome"],flags=r["events"],source=b["id"],motor=x["motor"],
                state_equal=m["state_sha256"]==b["metrics"]["state_sha256"],
                solver_equal=r["code_sha256"]==b["code_sha256"],
                changed_fields=sorted(k for k,v in b["metrics"].items() if m[k]!=v),
                peak_mm_s=x["slide_peak_mm_s"],drift_mm=x["slide_mm"],
                center_mm=m["center_mm"],lower_mm=m["lower_drift_mm"],overlap=m["overlap"],
                clearance_mm=m["hold_min_mm"],p90_mm=m["p90_mm"],retreat_mm=m["retreat_mm"],
                lower_rise_mm=m["lower_rise_mm"],compare=compare(r,b))


def catalog(g,media=False):
    result=[]
    if not media:
        previous=json.loads(END.read_text())["clips"]
    for i,(r,b) in enumerate(zip(g["stackmotor"],g["twohands"][18:21],strict=True)):
        name=f".local/clips/stackmotor-{i:04d}"
        item=json.loads((ROOT/(name+".json")).read_text()) if media else dict(previous[i])
        assert item["id"]==r["id"] and item["renderer"]==r["performance"]["renderer"]
        assert item["seconds"]==14.8 and item["frames"]==296 and not item["replay"]
        assert item["fps"]==FPS and item["slow"]==1 and item["file"]==name+".mp4"
        assert item["trace"]==name+".csv" and len(item["trace_sha256"])==len(item["sha256"])==64
        if media:
            inspect(r,item)
        start=HOLD+i*(item["seconds"]+HOLD)
        item.update(cut_s=[round(start,2),round(start+item["seconds"],2)],**details(r,b))
        result.append(item)
    assert [row["state_equal"] for row in result]==[True,False,False]
    assert all(row["compare"]["within"] for row in result)
    return result


@lru_cache(maxsize=1)
def lettering():
    return font(17,"Bold"),font(22,"Bold")


def strip(item,curve,frame):
    # 100 ms snapshots. Hold each for two video frames. Initial shift is known.
    line=frame//2
    drift,height=curve[line-1][7:9] if line else (0.,0.)
    label,number=lettering()
    img=Image.new("RGB",(SIZE[0],EXTRA),(28,51,64))
    draw=ImageDraw.Draw(img)
    for x,key,value in ((18,"DRIVE",item["motor"].title() if item["motor"]=="GUIDE" else item["motor"]),
                        (190,"LOWER CENTER SHIFT",f"{drift:.4f} mm"),
                        (517,"LOWER PEAK RISE",f"{height:.3f} mm"),
                        (835,"SAMPLE",f"{line/10:.1f} s"),
                        (1030,"ORIGINAL GATES",item["outcome"].upper())):
        draw.text((x,10),key,font=label,fill=GREY)
        draw.text((x,34),value,font=number,fill=(AMBER if value=="FAIL" else TEAL) if x==1030 else WHITE)
    return img.tobytes()


def edl(clips):
    total=sum(r["frames"] for r in clips)+FPS*HOLD*(len(clips)+1)
    return dict(file=str(OUT.relative_to(ROOT)),clips=clips,frames=total,fps=FPS,seconds=total/FPS,
                size=list(DIMS),card_s=HOLD,cards=[list(r) for r in TEXT],end=list(END_CARD))


def check(m,g,media=False):
    assert {k:v for k,v in m.items() if k!="sha256"}==edl(catalog(g,media))
    assert len(m["sha256"])==64
    if media:
        assert hash_file(ROOT/m["file"])==m["sha256"]


def export(g):
    clips=catalog(g,True)
    m=edl(clips)
    target=OUT.with_suffix(".partial.mp4")
    frames=0
    def page(enc,*args):
        assert len(args[2])<=80 and font(23,'Bold').getlength(args[2])<1130
        block=card(*args).tobytes()+Image.new("RGB",(SIZE[0],EXTRA),NAVY).tobytes()
        for _ in range(HOLD*FPS):
            enc.send(block)
        return HOLD*FPS
    with closing(ff.write_frames(str(target),DIMS,codec="libx264",quality=None,fps=FPS,
                 output_params=["-crf","17","-threads","2","-movflags","+faststart"])) as enc:
        enc.send(None)
        for (title,caption),item,r in zip(TEXT,clips,g["stackmotor"],strict=True):
            frames+=page(enc,title,caption,f'{item["id"]}   /   1×   /   Guided wrists   /   10 mm mesh')
            assert frames==round(FPS*item["cut_s"][0])
            with closing(ff.read_frames(str(ROOT/item["file"]),input_params=["-threads","1"])) as raw:
                info=next(raw)
                assert info["size"]==SIZE and info["fps"]==FPS
                for i,frame in enumerate(raw):
                    enc.send(frame+strip(item,r["metrics"]["curve"],i))
                    frames+=1
            assert frames==round(FPS*item["cut_s"][1])
        frames+=page(enc,*END_CARD)
    assert frames==m["frames"]
    with closing(ff.read_frames(str(target),input_params=["-threads","1"])) as read:
        assert next(read)["size"]==DIMS and sum(1 for _ in read)==frames
    m["sha256"]=hash_file(target)
    if OUT.exists() and hash_file(OUT)!=m["sha256"]:
        raise FileExistsError("Original cut preserved. Compare partial before replacement.")
    target.replace(OUT)
    manifest=json.dumps(m,indent=2,ensure_ascii=False)+"\n"
    if END.exists() and END.read_text()!=manifest:
        raise FileExistsError("Review prior manifest")
    atomic(END,manifest)
    print(m["file"],m["seconds"],m["sha256"])


if __name__=="__main__":
    with Budget().reserve(110_000_000):
        export(groups(INPUTS))
