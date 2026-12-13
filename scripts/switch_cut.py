"""Edit the live F38t cameras on the same clock. Retain the frame at the guard."""
from contextlib import closing
import csv
import json

import imageio_ffmpeg as ff
from PIL import Image,ImageDraw

from robot.film import WHITE,TEAL,GREY,NAVY,AMBER
from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from scripts.paired_cut import face,frames
from scripts.reel import SIZE,FPS,card
from scripts.switch_views import inspect,INPUTS
from scripts.cloth_report import groups

INDEX=ROOT/"evidence/switch_cut.json"
INTRO=("Release the vacuum switch",
       "The stick is back at the rail. Watch the yellow switch under the upper hand. The lower hand keeps the same load. Both hands open on the original schedule.",
       "Assisted return    /    E 196    /    MuJoCo at 8 kHz")
END=("Test the grip before release",
     "Both runs clear the operating check. Only the lighter hold clears the 1.60 mm development limit here. Both readings reach zero at the end.",
     "Simulated switch and support    /    No household fit measurement")
HOLD=5
PAUSE=3
GUARD=114
LO=33.65
HI=39.65
RESUME=40.90
LAST=44.90


def edl():
    a,b,old,new=json.loads((ROOT/"evidence/switchfilm.json").read_text())
    assert all(m["fps"]==FPS and not m["replay"] and m["release_s"]==40.06 for m in [a,b,old,new])
    for detail,full in ((a,old),(b,new)):
        assert detail["source"]==full["source"] and detail["guard_frame"]==GUARD
        assert detail["slow"]==10 and full["slow"]==1 and full["frames"]>=frames(LAST)
        assert detail["residual_mm"]==full["residual_mm"] and detail["frames"]==240
    assert a["residual_mm"]>1.60>b["residual_mm"]
    marker=frames(HOLD)+frames(HI)-frames(LO)
    guard=marker+GUARD
    after=marker+frames(PAUSE)+a["frames"]
    ending=after+frames(LAST)-frames(RESUME)
    return dict(file=".local/switch.mp4",fps=FPS,seconds=ending/FPS+HOLD,frames=ending+frames(HOLD),
                close_frame=marker,guard_frame=guard,guard_s=guard/FPS,extra_frames=frames(PAUSE),
                resume_frame=after,end_card_frame=ending,context_s=[[LO,HI],[RESUME,LAST]],
                intro=list(INTRO),outro=list(END),sources=[a,b,new])


def verify(m,media=False):
    assert {k:v for k,v in m.items() if k!="sha256"}==edl() and len(m["sha256"])==64
    if media:
        assert hash_file(ROOT/m["file"])==m["sha256"]
        for v in m["sources"]:
            for key in ("file","trace"):
                assert hash_file(ROOT/v[key])==v["sha256" if key=="file" else "trace_sha256"]


def read(view,start=0,stop=None):
    with (ROOT/view["trace"]).open() as f:
        data=list(csv.DictReader(f))
    assert len(data)==view["frames"]
    with closing(ff.read_frames(str(ROOT/view["file"]),input_params=["-threads","1"])) as dec:
        meta=next(dec)
        assert meta["size"]==SIZE and meta["fps"]==FPS and abs(meta["duration"]-view["seconds"])<.001
        for i in range(view["frames"] if stop is None else stop):
            raw=next(dec)
            if i<start:
                continue
            if view["slow"]==1:
                assert abs(float(data[i]["t"])-i/FPS)<1.e-7
                yield raw
            else:
                yield Image.frombytes("RGB",SIZE,raw),{k:float(v) for k,v in data[i].items()}


def compose(pair,views,i):
    canvas=Image.new("RGB",SIZE,NAVY)
    draw=ImageDraw.Draw(canvas)
    def text(x,y,value,size=20,color=WHITE,bold=False,width=595):
        f=face(size,bold)
        assert draw.textlength(value,font=f)<=min(width,SIZE[0]-x),value
        draw.text((x,y),value,anchor="lt",font=f,fill=color)
    at=i==GUARD
    text(24,18,"ASSISTED VACUUM    /    SIMULATION    /    8 kHz",17,TEAL,True)
    text(24,51,"Switch travel at release",33,WHITE,True)
    stamp=pair[0][1]["offset_ms"]
    assert stamp==pair[1][1]["offset_ms"]==-400+i*5
    text(650,18,"Guard frame held for 3 s" if at else "Playback at 1/10 speed",18,AMBER if at else TEAL,True)
    text(650,54,f"{stamp:+.0f} ms from release",24,WHITE,True)
    text(24,100,"Button travel limit at +170 ms    /    1.60 mm",19,GREY)
    text(650,100,"Positive load closes the hand",19,GREY)
    for j,((src,row),view) in enumerate(zip(pair,views,strict=True)):
        x=24+624*j
        image=src.crop((16,90,880,634)).resize((608,383),Image.Resampling.LANCZOS)
        canvas.paste(image,(x,140))
        v=row["trigger"]
        assert -.02<=v<=3.2 and row["end_ms"]==stamp+.125
        color=AMBER if at and v>1.60 else TEAL if at else WHITE
        draw.rectangle((x,537,x+607,546),fill="#344955")
        draw.rectangle((x,537,x+round(607*max(0.,v)/3.2),546),fill=color)
        draw.rectangle((x+302,531,x+305,552),fill=AMBER)
        for col,(name,z,unit) in enumerate((("Button",v,"mm"),("Spring",row["spring_N"],"N"),("Request",row["close_N"],"N"))):
            xx=x+204*col
            text(xx,568,name,19,GREY)
            text(xx,594,f"{z:.3f} {unit}" if col==0 else f"{z:+.2f} {unit}",24,color if col==0 else WHITE,True,193)
        text(x,651,view["id"],17,GREY)
        if at:
            text(x+298,651,"Above limit" if v>1.60 else "Within limit",18,color,True)
            assert abs(view["residual_mm"]-v)<1.e-6
    return canvas.tobytes()


def stream(m):
    a,b,new=m["sources"]
    first=card(*INTRO)
    for _ in range(frames(HOLD)):
        yield first
    yield from read(new,frames(LO),frames(HI))
    for i,pair in enumerate(zip(read(a),read(b),strict=True)):
        out=compose(pair,[a,b],i)
        yield out
        if i==GUARD:
            for _ in range(frames(PAUSE)):
                yield out
    yield from read(new,frames(RESUME),frames(LAST))
    end=card(*END)
    for _ in range(frames(HOLD)):
        yield end


def build():
    inspect(groups(INPUTS),media=True)
    m=edl()
    out=ROOT/m["file"]
    temp=out.with_suffix(".partial.mp4")
    if temp.exists():
        raise FileExistsError(temp)
    with closing(ff.write_frames(str(temp),SIZE,codec="libx264",quality=None,fps=FPS,
                 output_params=["-crf","17","-threads","2","-movflags","+faststart"])) as enc:
        enc.send(None)
        for n,frame in enumerate(stream(m),1):
            enc.send(frame)
    assert n==m["frames"]
    with closing(ff.read_frames(str(temp),input_params=["-threads","1"])) as dec:
        meta=next(dec)
        assert meta["size"]==SIZE and meta["fps"]==FPS and meta["duration"]==m["seconds"]
        assert sum(1 for _ in dec)==n
    m["sha256"]=hash_file(temp)
    if out.exists() and hash_file(out)!=m["sha256"]:
        previous=out.with_name(out.stem+"-"+hash_file(out)[:12]+out.suffix)
        if previous.exists():
            assert hash_file(previous)==hash_file(out)
        else:
            out.rename(previous)
    temp.replace(out)
    verify(m,True)
    atomic(INDEX,json.dumps(m,indent=2,sort_keys=True)+"\n")
    print(m["frames"],m["seconds"],m["guard_s"],m["sha256"])


if __name__=="__main__":
    with Budget().reserve(160_000_000):
        build()
