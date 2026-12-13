"""One continuous G1 kitchen run, its earlier miss and selected control excerpts."""
from contextlib import closing
import json

import imageio_ffmpeg as ff
from PIL import Image,ImageDraw

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from robot.film import font,WHITE,TEAL,AMBER,NAVY
from scripts.reel import SIZE,FPS,card

OUT=".local/household.mp4"
INDEX=ROOT/"evidence/home_cut.json"
DIMS=SIZE[0],SIZE[1]+96
INTRO=("One machine, different jobs",
       "One mobile base carries two arms. The controller knows each target pose. Encoders and wheel odometry guide motion. All objects respond to contact.",
       "Simulation   /   Known scenes   /   4 kHz physics   /   Original speed")
OUTRO=("Where the robot needs work",
       "Eleven of fifteen nominal actions passed. Both curved rims, a spoon and a sponge still fail. These scenes leave unfamiliar rooms and real hardware unproven.",
       "Development set   /   Same robot   /   No physical validation")
# All excerpts are at original speed. The timer on each source resets only at cuts.
CUTS=(
    ("trayfilm",0,18.,25.5,"Rail strike","The wrist guide hits the drawer side. The wheel support margin falls to zero."),
    ("trayfilm",2,0.,None,"One uncut sequence","A higher grasp leaves 6.6 mm clearance above the rail. No reset between actions."),
    ("homefilm",10,9.5,21.8,"Hand to hand","Both hands hold the carton briefly. The donor stays high until the receiver is clear."),
    ("homefilm",12,7.5,16.5,"Inside a sink","The empty cup clears the basin wall and reaches the drainboard. Dry contacts."),
    ("homefilm",14,11.75,18.5,"Palm brush","The brush covers 214 mm under load. Its bristle stiffness is assumed."),
    ("homefilm",6,11.75,18.5,"Sponge","Only 20 mm is in the load window. The minimum is 120 mm."),
    ("homefilm",2,4.6,9.1,"Bowl","The opposing wrist cases touch during closure. The bowl stays on the counter."),
    ("homefilm",3,7.1,13.85,"Plate","Both hands lift the rim. The first loses contact during rotation."),
    ("homefilm",4,5.5,11.25,"Spoon","The rounded pads close together. The spoon remains flat."),
)


def edit():
    files={k:json.loads((ROOT/"evidence"/(k+".json")).read_text()) for k in ("trayfilm","homefilm")}
    edl=[]
    i=5*FPS
    for name,index,lo,hi,title,body in CUTS:
        src=files[name][index]
        start=round(FPS*lo)
        end=src["frames"] if hi is None else round(FPS*hi)
        assert src["fps"]==FPS and 0<=start<end<=src["frames"] and src["input_mode"]=="E"
        assert not src["replay"]
        edl.append(dict(batch=name,index=index,id=src["id"],outcome=src["outcome"],source=src["source"],
                        sha256=src["sha256"],in_frame=start,out_exclusive=end,at_frame=i,
                        title=title,caption=body,continuous=(start==0 and end==src["frames"])))
        i+=end-start
    assert edl[1]["continuous"] and edl[1]["outcome"]=="pass"
    return files,dict(file=OUT,frames=i+6*FPS,fps=FPS,segments=edl,opening=5,closing=6)


def footer(item):
    good=item["outcome"]=="pass"
    mode="UNCUT" if item["continuous"] else "EXCERPT"
    img=Image.new("RGB",(DIMS[0],96),"#172f40")
    paint=ImageDraw.Draw(img)
    tint=TEAL if good else AMBER
    paint.rectangle((0,0,7,96),fill=tint)
    text=("PASS" if good else "MISS")+"    /    "+mode
    paint.text((1258,25),text,font=font(21,"Bold"),anchor="rm",fill=tint)
    paint.text((24,23),item["title"],font=font(26,"Bold"),anchor="lm",fill=WHITE)
    body=item["caption"]
    assert paint.textlength(body,font=font(23))<1225
    paint.text((24,64),body,font=font(23),anchor="lm",fill=WHITE)
    return img.tobytes()


def verify(result,media=False):
    check(result,media,edit)


def check(result,media,recipe):
    files,spec=recipe()
    assert result==dict(spec,sha256=result["sha256"])
    if not media:
        return
    p=ROOT/result["file"]
    assert hash_file(p)==result["sha256"]
    n,_=ff.count_frames_and_secs(str(p))
    assert n==result["frames"]
    for item in spec["segments"]:
        src=files[item["batch"]][item["index"]]
        assert hash_file(ROOT/src["file"])==item["sha256"]


def build():
    render(edit,INDEX,INTRO,OUTRO)


def render(recipe,index,intro,outro):
    files,edl=recipe()
    if index.exists():
        raise FileExistsError("Published cut already exists. Preserve the source digests.")
    dest=ROOT/edl["file"]
    if dest.exists():
        raise FileExistsError(dest)
    tmp=dest.with_suffix(".render.mp4")
    blank=Image.new("RGB",(SIZE[0],96),NAVY).tobytes()
    i=0
    reserve=Budget()
    with reserve.reserve(175000000,"optional") as still_allowed:
        with closing(ff.write_frames(str(tmp),DIMS,fps=FPS,quality=None,codec="libx264",
                     output_params=["-crf","18","-threads","3","-movflags","+faststart"])) as enc:
            enc.send(None)
            first=card(*intro).tobytes()+blank
            for _ in range(edl["opening"]*FPS):
                enc.send(first)
                i+=1
            for item in edl["segments"]:
                assert i==item["at_frame"]
                src=files[item["batch"]][item["index"]]
                band=footer(item)
                assert hash_file(ROOT/src["file"])==src["sha256"]
                with closing(ff.read_frames(str(ROOT/src["file"]),input_params=["-threads","1"])) as dec:
                    meta=next(dec)
                    assert meta["size"]==SIZE and meta["fps"]==FPS
                    for j in range(item["out_exclusive"]):
                        raw=next(dec)
                        if j>=item["in_frame"]:
                            enc.send(raw+band)
                            i+=1
                still_allowed()
            last=card(*outro).tobytes()+blank
            for _ in range(edl["closing"]*FPS):
                enc.send(last)
                i+=1
        assert i==edl["frames"]
        tmp.replace(dest)
        result=dict(edl,sha256=hash_file(dest))
        check(result,True,recipe)
        atomic(index,json.dumps(result,indent=2,sort_keys=True)+"\n")
        print(i,"frames,",i/FPS,"s,",dest.stat().st_size,"bytes")


if __name__=="__main__":
    build()
