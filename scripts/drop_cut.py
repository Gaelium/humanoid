"""F35h. Keep the three complete recorded motions with a quarter-second coverage trace."""
from contextlib import closing
import csv
from functools import lru_cache
import json

import imageio_ffmpeg as ff
import numpy as np
from PIL import Image,ImageDraw

from robot.film import font,WHITE,TEAL,GREY,NAVY,AMBER
from robot.ledger import ROOT,atomic,hash_file
from robot.storage import Budget
from scripts.cloth_report import E,groups
from scripts.reel import SIZE,FPS,card

INPUTS="spreadwait drumload waitfilm"
END=E/"waitfilm.json"
OUT=ROOT/".local/free-drop.mp4"
EXTRA=96
DIMS=SIZE[0],SIZE[1]+EXTRA
HOLD=5
TEXT=(
    ("A flat finish hides grip movement",
     "Start 5. Two pairs of locked cylinders approach after a free drop. The cloth moves 14.16 mm relative to one hand during lift, above the 12 mm limit."),
    ("A second free drop",
     "Start 1. The same 240 × 320 mm sheet lands in a different shape. Watch the hem spread and the forces fall to zero after release."),
    ("A finer sheet and a faster solver clock",
     "Start 1 again. Halve mesh pitch and timestep. This pass repeats the outcome, while the measured lift displacement changes."))
END_CARD=("One start passed at both settings",
          "The guided hands use known wrist trajectories. Separate tests with motor-driven jaws passed seven of eight attempts. Start 5 still depends on contact assumptions.",
          "Unbroken table   /   Small cotton proxy   /   No physical test")


def inspect(item):
    for field,digest in (("trace","trace_sha256"),("file","sha256")):
        assert hash_file(ROOT/item[field])==item[digest]
    with (ROOT/item["trace"]).open() as data:
        samples=list(csv.DictReader(data))
    assert len(samples)==item["frames"]
    for i,p in enumerate(samples):
        assert set(p)=={"t","first","second","height","span"}
        assert np.isfinite([float(x) for x in p.values()]).all()
        assert abs(float(p["t"])-i/FPS)<1.e-7
    assert float(samples[-1]["first"])==float(samples[-1]["second"])==0.
    with closing(ff.read_frames(str(ROOT/item["file"]),input_params=["-threads","1"])) as raw:
        meta=next(raw)
        assert meta["size"]==SIZE and meta["fps"]==FPS and sum(1 for _ in raw)==item["frames"]


def details(r,b):
    m=r["metrics"]
    assert r["initial"]==dict(b["initial"],repeat_of=b["id"]) and r["assets_sha256"]==b["assets_sha256"]
    assert r["mode"]=="M" and not (r["interventions"] or r["retries"])
    assert r["outcome"]==b["outcome"] and r["events"]==b["events"]
    assert m==b["metrics"] and len(m["state_sha256"])==64
    assert m["end_force_N"]==0. and m["persistent_rest"]
    return dict(outcome=r["outcome"],flags=r["events"],source=b["id"],
                state_equal=m["state_sha256"]==b["metrics"]["state_sha256"],metrics_equal=True,
                solver_equal=r["code_sha256"]==b["code_sha256"],start=r["initial"]["drop_case"],
                mesh_mm=round(240./(r["initial"]["mesh"][0]-1)),lift_shift_mm=max(m["tracking_mm"]),
                projection=m["projection"],gain_pp=m["gain_pp"],retreat_mm=m["retreat_mm"])


def catalog(g,media=False):
    records=[]
    if not media:
        previous=json.loads(END.read_text())["clips"]
    for i,(r,idx) in enumerate(zip(g["waitfilm"],(2,3,7),strict=True)):
        name=f".local/clips/waitfilm-{i:04d}"
        item=json.loads((ROOT/(name+".json")).read_text()) if media else dict(previous[i])
        assert item["id"]==r["id"] and item["renderer"]==r["performance"]["renderer"]
        assert item["seconds"]==15.8 and item["frames"]==316 and not item["replay"]
        assert item["fps"]==FPS and item["slow"]==1 and item["file"]==name+".mp4"
        assert item["trace"]==name+".csv" and len(item["trace_sha256"])==len(item["sha256"])==64
        if media:
            inspect(item)
        start=HOLD+i*(item["seconds"]+HOLD)
        item.update(cut_s=[round(start,2),round(start+item["seconds"],2)],
                    **details(r,g["spreadwait"][idx]))
        records.append(item)
    return records


@lru_cache(maxsize=1)
def lettering():
    return font(17,"Bold"),font(23,"Bold")


def strip(item,samples,frame):
    t=frame/FPS
    values=[s for s in samples if s[0]<=t+.00001]
    ratio=f"{values[-1][1]*100:.1f}%" if values else "—"
    label,number=lettering()
    img=Image.new("RGB",(SIZE[0],EXTRA),(26,49,62))
    draw=ImageDraw.Draw(img)
    a,b=248,733
    def xy(time,y):
        return (a+round((b-a)*time/15.78),73-round(55*y))
    draw.line((a,73,b,73),fill=(66,88,102),width=1)
    draw.line((xy(0.,.9),xy(15.78,.9)),fill=(108,144,152),width=1)
    draw.text((b+8,14),"90%",font=label,fill=GREY)
    if values:
        points=[xy(s[0],s[1]) for s in values]
        if len(points)>1:
            draw.line(points,fill=TEAL,width=3)
        x,y=points[-1]
        draw.ellipse((x-4,y-4,x+4,y+4),fill=WHITE)
    score=f'{item["lift_shift_mm"]:.2f} / 12 mm' if t>=8.15 else "Pending"
    for x,key,value in ((18,"PROJECTED AREA",ratio),(841,"LIFT SHIFT",score),
                        (1090,"LIFT CHECK",("PASS" if item["lift_shift_mm"]<=12. else "FAIL") if t>=8.15 else "—")):
        draw.text((x,13),key,font=label,fill=GREY)
        draw.text((x,41),value,font=number,fill=AMBER if value=="FAIL" else TEAL if value=="PASS" else WHITE)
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
        assert font(52,"Bold").getlength(args[0])<1130 and font(23,"Bold").getlength(args[2])<1130
        block=card(*args).tobytes()+Image.new("RGB",(SIZE[0],EXTRA),NAVY).tobytes()
        for _ in range(HOLD*FPS):
            enc.send(block)
        return HOLD*FPS
    with closing(ff.write_frames(str(target),DIMS,codec="libx264",quality=None,fps=FPS,
                 output_params=["-crf","17","-threads","2","-movflags","+faststart"])) as enc:
        enc.send(None)
        for (title,caption),item,r in zip(TEXT,clips,g["waitfilm"],strict=True):
            frames+=page(enc,title,caption,f'{item["id"]}   /   1×   /   Guided wrists   /   {item["mesh_mm"]} mm mesh')
            assert frames==round(FPS*item["cut_s"][0])
            with closing(ff.read_frames(str(ROOT/item["file"]),input_params=["-threads","1"])) as raw:
                info=next(raw)
                assert info["size"]==SIZE and info["fps"]==FPS
                for i,frame in enumerate(raw):
                    enc.send(frame+strip(item,r["metrics"]["spread_history"],i))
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
