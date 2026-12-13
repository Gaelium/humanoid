"""Paired continuous replays of the selected depth and known-scene originals."""
from contextlib import closing,ExitStack
import csv
from functools import lru_cache
import json
import math
import textwrap

import imageio_ffmpeg as ff
import numpy as np
from PIL import Image,ImageDraw

from robot.film import NAVY,WHITE,TEAL,AMBER,GREY,font
from robot.home_view import initial,camera_frame,environment
from robot.ledger import ROOT,atomic,digest,hash_file
from robot.storage import Budget
from scripts.cloth_report import groups,plt
from scripts.sight_report import detail

SIZE=1920,1080
FPS=20
INDEX=ROOT/"evidence/sight_cut.json"
OUT=".local/sight.mp4"
SLATE=5*FPS
FINISH=7*FPS
TEXT=(
    ("cup","nominal","Turn a cup",
     "One frame locates the cup. Both runs use the same delayed feedback and execute at their original speed."),
    ("cup","same","A different starting position",
     "The second cup changes size and location in a familiar layout. Both approaches work."),
    ("mug","both","The grasp that slipped",
     "Both runs report contact. In the left view the mug slips more than 12 mm despite a normal grip reading."),
    ("plate","room","A wall in the path",
     "The depth fit misses a side wall. The wrist hits it before reaching the plate. This is a simulated failure."),
    ("handoff","nominal","Passing a carton",
     "Follow the load from the first arm to the second. The donor must release and leave room for the other wrist."))
END=("What one frame missed",
     "The robot completed 54 of 75 requests from depth and 63 with known geometry. Five of the nine losses involved side walls. Grip readings missed a slipping mug.",
     "Development scenes   /   No retries   /   No physical qualification")
DARK="#081d2b"
PANEL="#183446"
PURE="#91caf5"
F=lru_cache(None)(font)


def words(d,x,y,s,n,fill=WHITE,weight="Regular",anchor="lm",width=None):
    face=F(n,weight)
    if width and d.textlength(s,font=face)>width:
        raise ValueError(s)
    d.text((x,y),s,fill=fill,font=face,anchor=anchor)


def paragraph(d,x,y,line,n,limit,length):
    for j,part in enumerate(textwrap.wrap(line,width=limit)):
        words(d,x,y+round(1.42*n)*j,part,n,width=length)


def range_view(r):
    c=r["initial"]
    _,m,v,_=initial(c,environment(c))
    _,_,im=camera_frame(c,m,v)
    assert digest(im.astype("<u2").tobytes())==r["metrics"]["image_sha256"]
    rgb=plt.get_cmap("viridis")(np.clip((im.astype(float)-280.)/1620.,0.,1.),bytes=True)[:,:,:3]
    rgb[im==0]=[8,29,43]
    return Image.fromarray(rgb).resize((896,672),Image.Resampling.NEAREST)


def intro(n,r):
    k,cell,heading,caption=TEXT[n]
    img=Image.new("RGB",SIZE,NAVY)
    d=ImageDraw.Draw(img)
    words(d,78,95,f"0{n+1}   /   05      •      HOUSEHOLD MANIPULATION     /     SIMULATION",30,TEAL,"Bold")
    d.line((78,165,1834,165),fill=PANEL,width=4)
    words(d,78,290,heading,49,WHITE,"Bold",width=815)
    paragraph(d,78,416,caption,37,37,830)
    words(d,78,756,"Left     /    One depth frame",33,TEAL,"Bold")
    words(d,78,827,"Right   /    Known scene",33,PURE,"Bold")
    words(d,78,969,"Same robot    •    1× speed    •    Uncut attempts",27,GREY)
    img.paste(range_view(r),(938,245))
    words(d,938,205,"Simulated depth at rest",26,WHITE,"Bold")
    words(d,938,962,"0.28 m",25,GREY)
    words(d,1834,962,"1.90 m",25,GREY,anchor="rm")
    cm=plt.get_cmap("viridis")
    for j,rgb in enumerate(cm(np.linspace(0.,1.,640),bytes=True)):
        d.line((1066+j,955,1066+j,969),fill=tuple(rgb[:3]))
    words(d,1385,1012,"Dark pixels have no return",23,GREY,anchor="mm")
    return img


def conclusion():
    img=Image.new("RGB",SIZE,NAVY)
    d=ImageDraw.Draw(img)
    words(d,135,204,"SAME STARTS    /    15 ACTIONS    /    SIMULATION",31,TEAL,"Bold")
    words(d,135,332,END[0],69,WHITE,"Bold")
    paragraph(d,135,508,END[1],44,63,1620)
    words(d,135,885,END[2],32,GREY)
    return img


def chapter(j,items,rows):
    p=items[2*j:2*j+2]
    a,e=[rows[q["id"]] for q in p]
    assert a["mode"]=="A" and e["mode"]=="E"
    assert (a["initial"]["task"],a["initial"]["cell"])==TEXT[j][:2]
    assert a["metrics"]["initial_sha256"]==e["metrics"]["initial_sha256"]
    assert a["metrics"]["room_sha256"]==e["metrics"]["room_sha256"]
    assert all(q["fps"]==FPS and not q["replay"] for q in p)
    clips=[]
    for q,r in zip(p,(a,e),strict=True):
        v=detail(r)
        clips.append(dict(id=q["id"],source=q["source"],sha256=q["sha256"],
                          trace_sha256=q["trace_sha256"],input=r["mode"],accepted=v["accepted"],
                          frames=q["frames"],complete=True,touch=r["metrics"]["touch"]))
    return dict(chapter=j+1,image_sha256=a["metrics"]["image_sha256"],intro=SLATE,clips=clips,
                frames=max(q["frames"] for q in p),title=TEXT[j][2],description=TEXT[j][3])


def plan():
    items=json.loads((ROOT/"evidence/sightfilm.json").read_text())
    rows={r["id"]:r for r in groups("sightfilm")["sightfilm"]}
    assert len(items)==len(rows)==2*len(TEXT)
    parts=[]
    at=0
    for j in range(len(TEXT)):
        segment=chapter(j,items,rows)
        parts.append(dict(segment,slate_at=at,motion_at=at+SLATE))
        at+=SLATE+segment["frames"]
    return items,rows,dict(file=OUT,size=list(SIZE),fps=FPS,segments=parts,closing=list(END),
                           closing_frames=FINISH,frames=at+FINISH)


def verify(result,media=False):
    items,_,expected=plan()
    assert result==dict(expected,sha256=result["sha256"])
    if media:
        assert hash_file(ROOT/OUT)==result["sha256"]
        assert ff.count_frames_and_secs(str(ROOT/OUT))[0]==result["frames"]
        with closing(ff.read_frames(str(ROOT/OUT),input_params=["-threads","1"])) as movie:
            header=next(movie)
            assert header["size"]==SIZE and header["fps"]==FPS
        for q in items:
            assert hash_file(ROOT/q["file"])==q["sha256"]
            assert hash_file(ROOT/q["trace"])==q["trace_sha256"]


def header(j):
    img=Image.new("RGB",SIZE,NAVY)
    d=ImageDraw.Draw(img)
    words(d,64,63,TEXT[j][2],42,WHITE,"Bold")
    words(d,1856,63,"SIMULATION    /    MATCHED STARTS    /    1×",27,GREY,"Bold","rm")
    for x,title,tint in ((64,"Depth-guided",TEAL),(992,"Known geometry",PURE)):
        d.rectangle((x,120,x+863,130),fill=tint)
        words(d,x,173,title,32,tint,"Bold")
        d.rectangle((x,768,x+863,992),fill=PANEL)
    return img


def glass(img,x,frame,q,row,i,trace,take,release):
    # Crop original main and detail viewports. No synthetic motion, time warp or interpolation.
    draw=ImageDraw.Draw(img)
    t=i/FPS
    outcome=bool(detail(row)["accepted"])
    if i>=len(trace):
        words(draw,x+432,478,"Attempt ended",35,GREY,"Bold","mm")
        words(draw,x+432,544,"Pass" if outcome else "Miss",40,TEAL if outcome else AMBER,"Bold","mm")
        return
    a=trace[i]
    assert abs(float(a["t"])-t)<1.e-7
    src=Image.frombytes("RGB",(1280,720),next(frame))
    img.paste(src.crop((16,90,880,634)),(x,206))
    img.paste(src.crop((896,90,1264,314)),(x,768))
    words(draw,x+864,173,f"{q['id'].split('-')[0]}-{row['case']:04d}    /    {t:05.2f} s",26,GREY,anchor="rm")
    drift=a["sampled_peak"]
    words(draw,x+395,813,"Peak drift",24,GREY)
    words(draw,x+838,813,f"{drift:.2f} mm",29,AMBER if drift>8 else WHITE,"Bold","rm")
    touch=row["metrics"]["touch"]
    gap=f'{touch["gap_mm"]:.1f} mm' if i>=take else "—"
    ok=i<take or not touch["flag_grip"]
    words(draw,x+395,882,"Gap at lift",24,GREY)
    words(draw,x+838,882,gap,29,WHITE if ok else AMBER,"Bold","rm")
    words(draw,x+395,947,"Grip check",24,GREY)
    label="Waiting" if i<take else "Grip alert" if not ok else "Carry alert" if (
            i>=release and touch["flag_carry"]) else "Clear" if i>=release else "Grip OK"
    words(draw,x+838,947,label,28,AMBER if "alert" in label else WHITE,"Bold","rm")
    hit=row["event_s"].get("collision",math.inf)
    if i>=len(trace)-2*FPS:
        note="FINAL PASS" if outcome else "FINAL MISS"
        if not outcome:
            note+="    /    "+("Wrist hit the side wall" if math.isfinite(hit) else "Grip drift exceeded 8 mm")
    elif t>=hit:
        note="Wrist collision   /   Simulation continues"
    else:
        note="No regrasp    /    Delayed feedback"
    words(draw,x,1036,note,26,AMBER if t>=hit or note.startswith("FINAL MISS") else GREY,"Bold",width=865)


def open_clip(q,stack):
    video=ROOT/q["file"]
    assert hash_file(video)==q["sha256"] and hash_file(ROOT/q["trace"])==q["trace_sha256"]
    frames=stack.enter_context(closing(ff.read_frames(str(video),input_params=["-threads","1"])))
    meta=next(frames)
    assert meta["size"]==(1280,720) and meta["fps"]==FPS
    with (ROOT/q["trace"]).open() as f:
        t=list(csv.DictReader(f))
    assert len(t)==q["frames"]
    for row,peak in zip(t,np.maximum.accumulate([float(a["drift_mm"]) for a in t]),strict=True):
        row["sampled_peak"]=float(peak)
    first=next(i for i,a in enumerate(t) if a["phase"]=="Grip")
    take=next(i for i,a in enumerate(t) if i>first and a["phase"]!="Grip")
    release=next(i for i,a in enumerate(t) if a["phase"]=="Release")
    return frames,t,take,release


def render():
    items,rows,spec=plan()
    out=ROOT/OUT
    if INDEX.exists() or out.exists():
        raise FileExistsError("Preserve published edits")
    tmp=out.with_suffix(".render.mp4")
    with Budget().reserve(340_000_000,"optional") as check:
        with closing(ff.write_frames(str(tmp),SIZE,fps=FPS,quality=None,codec="libx264",macro_block_size=8,
                     output_params=["-crf","18","-threads","3","-movflags","+faststart"])) as enc:
            enc.send(None)
            for j,segment in enumerate(spec["segments"]):
                items2=items[2*j:2*j+2]
                data=[rows[a["id"]] for a in items2]
                raw=intro(j,data[0]).tobytes()
                for _ in range(SLATE):
                    enc.send(raw)
                with ExitStack() as stack:
                    clips=[open_clip(a,stack) for a in items2]
                    base=header(j)
                    for i in range(segment["frames"]):
                        img=base.copy()
                        for x,c,q,r in zip((64,992),clips,items2,data,strict=True):
                            glass(img,x,c[0],q,r,i,*c[1:])
                        enc.send(img.tobytes())
                    for c in clips:
                        assert next(c[0],None) is None
                check()
            final=conclusion().tobytes()
            for _ in range(FINISH):
                enc.send(final)
        tmp.replace(out)
        result=dict(spec,sha256=hash_file(out))
        verify(result,True)
        atomic(INDEX,json.dumps(result,indent=2,sort_keys=True)+"\n")
        print(spec["frames"],spec["frames"]/FPS,out.stat().st_size)


if __name__=="__main__":
    render()
