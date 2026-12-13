"""Pair original simulation cameras on a common cut clock. Never synthesize motion."""
import csv
import json
from functools import lru_cache
from contextlib import closing

from PIL import Image,ImageDraw
import imageio_ffmpeg as ff

from robot.ledger import ROOT,hash_file,atomic
from robot.film import font,WHITE,TEAL,GREY,NAVY,AMBER
from robot.storage import Budget
from scripts.reel import SIZE,FPS,card

OUT=".local/paired.mp4"
HOLD=5
CLOTH="Reference   /   Free cloth   /   10 mm mesh   /   Warp at 48 kHz"
KITCHEN="Control   /   Assisted   /   MuJoCo 3.3.7 at 4 kHz"
# The 250 ms offset aligns the two selected release observations.
CHAPTERS=(
    ("Where should the fingers land?",
     "On a bare table the same stepped fingers close near the edge and at the center. Watch how much cloth follows the lift.",
     "rackfilm",0,1,0.,0.,5.60,"1 mm inside the edge","Center","pinch"),
    ("The same command, two motors",
     "Two free layers. The full-width fingers release an empty pinch on M1. On M6 they lift the upper piece. The motor models are estimates.",
     "rackfilm",2,3,0.,0.,5.60,"Full width   /   M1","Full width   /   M6","layers"),
    ("Narrow the first contact",
     "Keep M1 and the 104 mm rear pad. A shorter strip at the front helps a ridge form. Watch the red piece as the upper one falls back.",
     "rackfilm",2,4,0.,0.,5.60,"104 mm front   /   M1","44 mm front   /   M1","layers"),
    ("A suspect force peak",
     "Assisted wash. The original solver put a contact in the wrong direction on the left. The force spike needs a separate check.",
     "loadedfilm",0,1,10.5,10.5,8.,"Full width   /   M6","Stepped   /   M6","wash"),
    ("Four millimeters more reach",
     "Watch the fingers open after the assisted unload. This start needs 2 mm of clearance. A later start still fails at 155 mm.",
     "loadedfilm",2,3,66.65,66.40,7.,"151 mm reach","155 mm reach","rack"))
END=("What still needs testing",
     "Selected paths show partial lifts and assisted dish motion. Edge pickup still fails. Check mesh sensitivity, real cloth, wet grip and loaded play before building.",
     "Simulation   /   Development starts   /   No physical qualification")


def frames(t):
    n=round(FPS*t)
    if abs(t*FPS-n)>1.e-7 or n<0:
        raise ValueError("Nonintegral frame")
    return n


def edl():
    items=[]
    at=0
    for title,detail,name,a,b,left,right,duration,x,y,kind in CHAPTERS:
        sources=json.loads((ROOT/("evidence/"+name+".json")).read_text())
        start=at+frames(HOLD)
        at=start+frames(duration)
        item=dict(title=title,detail=detail,kind=kind,cut_s=[start/FPS,at/FPS],views=[])
        for index,first,caption in ((a,left,x),(b,right,y)):
            m=sources[index]
            assert m["fps"]==FPS and not m["replay"] and m.get("slow",1)==1
            assert frames(first)+frames(duration)<=m["frames"]
            assert m["id"].startswith(f"{name}-{index:04d}-")
            if name=="rackfilm":
                assert m["exact"] and m["same_flags"]
            item["views"].append(dict(caption=caption,source_s=[first,(frames(first)+frames(duration))/FPS],
                **{k:m[k] for k in ("id","file","trace","sha256","trace_sha256","outcome")}))
        items.append(item)
    count=at+frames(HOLD)
    return dict(file=OUT,fps=FPS,frames=count,seconds=count/FPS,card_s=HOLD,items=items,end=list(END))


def verify(record,media=False):
    assert {k:v for k,v in record.items() if k!="sha256"}==edl()
    assert len(record["sha256"])==64
    if media:
        assert hash_file(ROOT/record["file"])==record["sha256"]
        for item in record["items"]:
            for v in item["views"]:
                assert hash_file(ROOT/v["file"])==v["sha256"]
                assert hash_file(ROOT/v["trace"])==v["trace_sha256"]


def read(view):
    p=ROOT/view["file"]
    q=ROOT/view["trace"]
    assert hash_file(p)==view["sha256"] and hash_file(q)==view["trace_sha256"]
    with q.open() as f:
        rows=list(csv.DictReader(f))
    lo,hi=map(frames,view["source_s"])
    with closing(ff.read_frames(str(p),input_params=["-threads","1"])) as video:
        meta=next(video)
        assert meta["size"]==SIZE and meta["fps"]==FPS
        for j in range(hi):
            raw=next(video)
            if j<lo:
                continue
            row={k:float(x) for k,x in rows[j].items()}
            assert abs(row["t"]-j/FPS)<.00001
            yield Image.frombytes("RGB",SIZE,raw),row


@lru_cache(maxsize=10)
def face(size,bold):
    return font(size,"Bold" if bold else "Regular")


def compose(item,number,j,count,pair):
    canvas=Image.new("RGB",SIZE,NAVY)
    draw=ImageDraw.Draw(canvas)
    kind=item["kind"]
    cloth=kind in ("pinch","layers")
    def text(x,y,string,size=20,color=WHITE,bold=False,right=False,limit=1250):
        f=face(size,bold)
        length=draw.textlength(string,font=f)
        assert length<=limit and length<=(x if right else SIZE[0]-x),(string,length,limit)
        draw.text((x,y),string,anchor="rt" if right else "lt",font=f,fill=color)
    text(24,18,f"SIMULATION    /    {number:02d} of {len(CHAPTERS):02d}     •     1×",17,TEAL,True)
    text(24,52,item["title"],32,WHITE,True)
    text(1256,21,CLOTH if cloth else KITCHEN,18,GREY,right=True,limit=710)
    text(1256,59,"Continuous pickup" if cloth else "Excerpt    /    original solver",18,GREY,right=True)
    for side,(src,obs) in enumerate(zip(item["views"],pair,strict=True)):
        image,row=obs
        x=24+side*624
        text(x,111,src["caption"],23,WHITE,True,limit=445)
        text(x+607,114,f"{row['t']:6.2f} s",20,GREY,True,True)
        # Camera regions from the original composition. Keep both views and the phase.
        view=image.crop((16,90,880,634)).resize((608,383),Image.Resampling.LANCZOS)
        canvas.paste(view,(x,148))
        close=image.crop((896,90,1264,314)).resize((183,111),Image.Resampling.LANCZOS)
        draw.rectangle((x+423,148,x+607,260),fill=NAVY)
        canvas.paste(close,(x+425,148))
        if cloth:
            metrics=[("Jaw gap","aperture_mm","mm"),("Top rise","rise","mm")]
            metrics.append(("Lower max","lower","mm") if kind=="layers" else ("Left 50 ms","left","N"))
            assert abs(row["aperture_mm"]-1000.*row["separation"]+16.)<.0001
        elif kind=="wash":
            metrics=[("Rail max","brush_max","N"),("Slide max","slider","mm/s"),("Plate drift","slip","mm")]
        else:
            metrics=[("Min bound","bound","mm"),("Slide max","slider","mm/s"),("Plate drift","slip","mm")]
        for i,(label,k,unit) in enumerate(metrics):
            px=x+204*i
            text(px,551,label,18,GREY)
            warn=(k=="bound" and row[k]<2.) or (k=="brush_max" and row[k]>15.) or (k=="slider" and row[k]>40.)
            text(px,579,f"{row[k]:.2f} {unit}",22,AMBER if warn else WHITE,True,limit=195)
        text(x,629,src["id"],17,GREY)
        passed=src["outcome"]=="pass"
        text(x+607,629,"PATH PASS" if passed else "PATH FAIL",17,TEAL if passed else AMBER,True,True)
    draw.rectangle((24,679,1255,683),fill="#384e5a")
    draw.rectangle((24,679,24+round(1231*(j+1)/count),683),fill=TEAL)
    return canvas.tobytes()


def notes(manifest):
    lines=["# Where the fingers land","",
           "Selected development repeats. Silent, 20 fps, native time.",
           "Each pair follows its own five-second card. Both original camera",
           "crops and trace times are preserved. The close-up is reduced.",
           "The unloading comparison aligns observations 0.25 s apart.",
           "The wash uses the original solver with a reversed contact",
           "on the full-width hand. See [the investigation](../evidence/wet.md).",
           "Cloth paths show complete guided pinches on free pieces.",
           "A path verdict includes checks outside the excerpt. No new",
           "physical, household or autonomy trials are counted.","",
           "| Cut s | Left ID | Left s | Right ID | Right s | Question |",
           "|---|---|---|---|---|---|"]
    def span(z):
        return f"{z[0]:.2f}–{z[1]:.2f}"
    for chapter in manifest["items"]:
        a,b=chapter["views"]
        lines.append(f"| {span(chapter['cut_s'])} | {a['id']} | {span(a['source_s'])} | {b['id']} | "
                     f"{span(b['source_s'])} | {chapter['title']} |")
    lines+=["","The gap is along the pinch axis. Lower max is the greatest",
            "height increase observed so far. Left 50 ms is a trailing mean",
            "of contact force on the left finger. Plate drift is the running",
            "peak in the hand. Minimum bound is the 200 Hz guide measurement.",
            "See [the loaded comparisons](../evidence/bite.md) and",
            "[dense gap bounds](../evidence/stem.md).","",
            f"Duration {manifest['seconds']:.2f} s. [Manifest](../evidence/paired.json).",
            "Run `python -m scripts.paired_cut` with the original local media.",
            "The movie remains at `.local/paired.mp4`.",""]
    return "\n".join(lines)


def build():
    m=edl()
    out=ROOT/m["file"]
    tmp=out.with_suffix(".partial.mp4")
    if tmp.exists():
        raise FileExistsError(tmp)
    total=0
    with closing(ff.write_frames(str(tmp),SIZE,codec="libx264",quality=None,fps=FPS,
                 output_params=["-crf","17","-threads","2","-movflags","+faststart"])) as enc:
        enc.send(None)
        for index,item in enumerate(m["items"],1):
            source=CLOTH if item["kind"] in ("pinch","layers") else KITCHEN
            intro=card(item["title"],item["detail"],source)
            for _ in range(frames(HOLD)):
                enc.send(intro)
                total+=1
            assert total==frames(item["cut_s"][0])
            n=frames(item["cut_s"][1])-total
            for i,frameset in enumerate(zip(*(read(view) for view in item["views"]),strict=True)):
                enc.send(compose(item,index,i,n,frameset))
                total+=1
            assert total==frames(item["cut_s"][1])
        end=card(*END)
        for _ in range(frames(HOLD)):
            enc.send(end)
            total+=1
    assert total==m["frames"]
    with closing(ff.read_frames(str(tmp),input_params=["-threads","1"])) as check:
        assert next(check)["size"]==SIZE and sum(1 for _ in check)==total
    m.update(sha256=hash_file(tmp))
    verify(m)
    if out.exists() and hash_file(out)!=m["sha256"]:
        # Keep the prior edit if a different encoder or revision produced it.
        previous=out.with_name(out.stem+"-"+hash_file(out)[:12]+out.suffix)
        if previous.exists():
            assert hash_file(previous)==hash_file(out)
        else:
            out.rename(previous)
    tmp.replace(out)
    verify(m,True)
    atomic(ROOT/"evidence/paired.json",json.dumps(m,indent=2)+"\n")
    atomic(ROOT/"video/paired.md",notes(m))
    print(m["frames"],m["seconds"],m["sha256"])


if __name__=="__main__":
    with Budget().reserve(90_000_000,"optional"):
        build()
