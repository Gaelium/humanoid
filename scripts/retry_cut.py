"""G9. Paired continuous recordings, 20 fps with measured time, aperture and support reserve."""
from contextlib import closing,ExitStack
import csv
import json
import math

import imageio_ffmpeg as ff
from PIL import Image,ImageDraw

from robot.film import NAVY,WHITE,TEAL,AMBER,GREY
from robot.ledger import ROOT,atomic,hash_file
from robot.storage import Budget
from scripts.cloth_report import groups
from scripts.recovery_report import detail,openings
from scripts.sight_cut import words,paragraph,SIZE,FPS,PANEL,PURE

INDEX=ROOT/"evidence/retry_cut.json"
OUT=".local/retry.mp4"
SLATE=5*FPS
ENDING=8*FPS
PARTS=(
    (("block","late"),("look","recover"),"A bump after the second image",
     "The timed check is too early. On the right, the jaws reopen before lift. The robot backs away and takes a new depth image."),
    (("spoon","late"),("stale","recover"),"Recovering a flat utensil",
     "Both runs start with the same commands. On the right, a narrow opening on the active hand triggers a retry."),
    (("cup","early"),("look","recover"),"The rim is in the way",
     "This time a planned second look works. On the right, the wrist descends onto the cup before a grip check can act. The retry cannot erase that failure."))
TITLES={"look":"Timed view","stale":"One view","recover":"Stop and retry"}
CLOSING=("What the grip check can recover",
         "Across nine development starts the robot passed three with one view, six with a timed view and seven with a conditional retry. The known-scene controller passed nine.",
         "Both cup retries failed the support and jaw speed checks. Check the path before descending. No physical trials.")


def plan():
    items=json.loads((ROOT/"evidence/retryfilm.json").read_text())
    data={r["id"]:r for r in groups("retryfilm")["retryfilm"]}
    media={q["id"]:q for q in items}
    assert data.keys()==media.keys()
    rows=list(data.values())
    segments=[]
    at=0
    for (task,when),strategies,title,note in PARTS:
        clips=[]
        for strategy in strategies:
            r,=[r for r in rows if (r["initial"]["task"],r["initial"]["pulse"],r["initial"]["policy"])
                               ==(task,when,strategy)]
            d=detail(r)
            q=media[r["id"]]
            assert q["fps"]==FPS and not q["replay"] and q["input_mode"]=="A"
            first=next(openings(r))
            clips.append(dict(id=q["id"],source=q["source"],sha256=q["sha256"],
                              trace_sha256=q["trace_sha256"],policy=strategy,initial=d["start"],
                              post=d["post"],accepted=d["accepted"],frames=q["frames"],complete=True,
                              alarm_s=first["warning_s"],stop_s=first["stop_s"],support_alert_s=d["support_alert_s"],
                              second_s=r["metrics"]["observations"][1]["time_s"] if d["views"]==2 else None,
                              simulated_s=d["seconds"],final_error_mm=d["end_mm"]))
        assert all(clips[0][k]==clips[1][k] for k in ("initial","post"))
        frames=max(c["frames"] for c in clips)
        segments.append(dict(title=title,task=task,when=when,description=note,at=at,from_frame=at+SLATE,
                             frames=frames,clips=clips))
        at+=SLATE+frames
    return media,data,dict(file=OUT,size=list(SIZE),fps=FPS,segments=segments,closing=list(CLOSING),
                           slate_frames=SLATE,closing_frames=ENDING,frames=at+ENDING)


def verify(result,media=False):
    files,_,spec=plan()
    assert result==dict(spec,sha256=result["sha256"])
    if media:
        assert hash_file(ROOT/OUT)==result["sha256"]
        assert ff.count_frames_and_secs(str(ROOT/OUT))[0]==result["frames"]
        with closing(ff.read_frames(str(ROOT/OUT),input_params=["-threads","1"])) as movie:
            meta=next(movie)
            assert meta["size"]==SIZE and meta["fps"]==FPS
        for section in spec["segments"]:
            for clip in section["clips"]:
                q=files[clip["id"]]
                assert hash_file(ROOT/q["file"])==q["sha256"]
                assert hash_file(ROOT/q["trace"])==q["trace_sha256"]


def open_clip(q,stack):
    assert hash_file(ROOT/q["file"])==q["sha256"] and hash_file(ROOT/q["trace"])==q["trace_sha256"]
    frames=stack.enter_context(closing(ff.read_frames(str(ROOT/q["file"]),input_params=["-threads","1"])))
    meta=next(frames)
    assert meta["size"]==(1280,720) and meta["fps"]==FPS
    with (ROOT/q["trace"]).open() as f:
        trace=list(csv.DictReader(f))
    assert len(trace)==q["frames"]
    return frames,trace


def intro(j,part):
    img=Image.new("RGB",SIZE,NAVY)
    d=ImageDraw.Draw(img)
    words(d,104,122,"DEPTH-GUIDED SIMULATION     /     RIGHT POST CAMERA     /     1×",29,TEAL,"Bold")
    words(d,1816,122,f"0{j+1}   /   03",29,GREY,"Bold","rm")
    words(d,100,296,part["title"],71,WHITE,"Bold",width=1720)
    paragraph(d,104,433,part["description"],44,68,1675)
    d.rectangle((104,699,1816,703),fill=PANEL)
    delay="0.42 s" if part["when"]=="early" else "2.23 s"
    words(d,104,797,"LATERAL TEST LOAD",27,GREY,"Bold")
    words(d,104,879,f"120 ms at {delay}",38,WHITE,"Bold")
    words(d,730,797,"LEFT RECORDING",27,GREY,"Bold")
    words(d,730,879,TITLES[part["clips"][0]["policy"]],38,PURE,"Bold")
    words(d,1310,797,"RIGHT RECORDING",27,GREY,"Bold")
    words(d,1310,879,"Stop and retry",38,TEAL,"Bold")
    return img


def end():
    img=Image.new("RGB",SIZE,NAVY)
    d=ImageDraw.Draw(img)
    words(d,104,135,"SIMULATION   /   THREE PAIRED CONDITIONS PER OBJECT",29,TEAL,"Bold")
    words(d,100,282,CLOSING[0],68,WHITE,"Bold",width=1700)
    paragraph(d,104,440,CLOSING[1],42,72,1695)
    d.rectangle((104,695,1816,699),fill=PANEL)
    paragraph(d,104,791,CLOSING[2],35,84,1695)
    return img


def header(segment):
    img=Image.new("RGB",SIZE,NAVY)
    d=ImageDraw.Draw(img)
    words(d,64,60,segment["title"],42,WHITE,"Bold",width=1000)
    words(d,1856,60,"SIMULATION    /    RIGHT POST DEPTH    /    1×",26,GREY,"Bold","rm",width=750)
    for x,q,tint in zip((64,992),segment["clips"],(PURE,TEAL),strict=True):
        d.rectangle((x,116,x+863,126),fill=tint)
        words(d,x,170,TITLES[q["policy"]],32,tint,"Bold")
        d.rectangle((x,768,x+863,992),fill=PANEL)
    return img


def glass(img,x,q,r,frame,trace,i):
    t=i/FPS
    d=ImageDraw.Draw(img)
    tip=q["support_alert_s"]
    risk=tip is not None and t>=tip
    collision=t>=r["event_s"].get("collision",math.inf)
    alarm=q["alarm_s"] is not None and t>=q["alarm_s"]
    color=TEAL if q["accepted"] else AMBER
    name="retryfilm-"+f"{r['case']:04d}"
    words(d,x+864,170,f"{name}   /   {min(t,q['simulated_s']):05.2f} s",25,GREY,anchor="rm",width=421)
    if i>=len(trace):
        words(d,x+432,430,"Recording ended",32,GREY,"Bold","mm")
        words(d,x+432,509,"PASS" if q["accepted"] else "FAIL",48,color,"Bold","mm")
        words(d,x+432,585,f"Final error   {q['final_error_mm']:.1f} mm",33,WHITE,anchor="mm")
        words(d,x+38,837,"No reset or time change",29,WHITE,"Bold")
        words(d,x+38,915,"The other attempt is continuing.",27,GREY)
        return
    a=trace[i]
    assert abs(float(a["t"])-t)<1.e-7
    src=Image.frombytes("RGB",(1280,720),next(frame))
    img.paste(src.crop((16,90,880,634)),(x,206))
    img.paste(src.crop((896,90,1264,314)),(x,768))
    phase=a["phase"]
    view=int(float(a["snapshots"]))
    words(d,x+395,808,phase,28,WHITE,"Bold",width=330)
    words(d,x+840,808,f"{view} view"+("s" if view!=1 else ""),22,GREY,anchor="rm")
    for at,label,key in ((877,"Jaw opening","aperture"),(944,"Min support margin","tip")):
        value=max(0.,float(a[key]))
        words(d,x+395,at,label,22,GREY)
        words(d,x+840,at,f"{value:4.1f} mm",26,AMBER if (key=="tip" and risk) else WHITE,"Bold","rm")
    if i>=len(trace)-FPS*2:
        note=("PASS" if q["accepted"] else "FAIL")+"   /   "
        note+=("Low support margin and jaw overspeed" if risk else "Pads collided" if collision
               else f"Final error   {q['final_error_mm']:.1f} mm")
        tint=color
    elif risk:
        note,tint=f"Support margin fell below 30 mm at {tip:.2f} s",AMBER
    elif collision:
        note,tint="Opposing pads collided after the empty close",AMBER
    elif alarm and q["policy"]!="recover":
        note,tint="Empty grip warning logged only",AMBER
    elif alarm and view==1:
        note,tint=f"Reopen command at {q['stop_s']:.2f} s",AMBER
    elif alarm:
        note,tint="New depth frame   /   Second and last approach",TEAL
    elif phase=="External push":
        note,tint="Applied lateral test force   /   120 ms",AMBER
    elif t<3.5:
        note,tint=f"Item displacement   {float(a['shift']):.1f} mm",GREY
    else:
        note,tint="Drive delay 20 ms    /    Hand readout delay 20 ms",GREY
    words(d,x,1035,note,25,tint,"Bold",width=864)


def render():
    files,rows,spec=plan()
    out=ROOT/OUT
    tmp=out.with_suffix(".render.mp4")
    if INDEX.exists() or out.exists() or tmp.exists():
        raise FileExistsError("Preserve existing edits")
    with Budget().reserve(340_000_000,"optional") as check:
        with closing(ff.write_frames(str(tmp),SIZE,fps=FPS,quality=None,codec="libx264",macro_block_size=8,
                     output_params=["-crf","18","-threads","3","-movflags","+faststart"])) as enc:
            enc.send(None)
            for j,part in enumerate(spec["segments"]):
                first=intro(j,part).tobytes()
                for _ in range(SLATE):
                    enc.send(first)
                with ExitStack() as stack:
                    clips=[open_clip(files[a["id"]],stack) for a in part["clips"]]
                    base=header(part)
                    for i in range(part["frames"]):
                        img=base.copy()
                        for x,q,f in zip((64,992),part["clips"],clips,strict=True):
                            glass(img,x,q,rows[q["id"]],*f,i)
                        enc.send(img.tobytes())
                    for frames,_ in clips:
                        assert next(frames,None) is None
                check()
            last=end().tobytes()
            for _ in range(ENDING):
                enc.send(last)
        tmp.replace(out)
        result=dict(spec,sha256=hash_file(out))
        verify(result,True)
        atomic(INDEX,json.dumps(result,indent=2,sort_keys=True)+"\n")
        print(spec["frames"],spec["frames"]/FPS,out.stat().st_size)


if __name__=="__main__":
    render()
