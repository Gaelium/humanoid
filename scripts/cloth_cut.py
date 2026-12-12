"""A focused, reproducible edit of four complete recorded repeats on a bare table."""
import json

import imageio_ffmpeg as ff

from scripts.reel import SIZE,FPS,card
from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget

CUT=[
    ("barefilm",1,"The rollers keep the cloth",
     "Both hands move the sheet. Watch the edge at the end. The rollers still hold material after retreat."),
    ("placefilm",0,"Lock the rollers",
     "The locked cylinders lift, carry and let go. The lightweight drive passes on a flat sheet at this resolution."),
    ("placefilm",2,"Keep the broad grip",
     "Round the working edge and withdraw 18 mm as the grip opens. The earlier pickup exceeds the drive speed limit."),
    ("placefilm",1,"Slow the pickup",
     "Increase damping from 58 to 72 N s/m. Both pairs clear the cloth. Their peak opening or closing speed is below 40 mm/s.")
]
START=("Can both hands let go?","Four guided simulations on an ordinary tabletop. Each starts with empty hands above a flat 240 × 320 mm sheet.",
       "Known state    /    Selected examples    /    10 mm mesh    /    Real-time playback")
END=("What the recordings miss","The wide rounded tips lost the grasp with finer pressure sampling. Neither design passed all mesh checks. A motor and real cloth still need testing.",
     "Refinement results    /    evidence/placement.md")
HOLD=5


def clips():
    for name,index,title,detail in CUT:
        items=json.loads((ROOT/f"evidence/{name}.json").read_text())
        s=items[index]
        assert s["id"].startswith(f"{name}-{index:04d}-") and s["within"] and not s["replay"]
        assert s["fps"]==FPS and s["slow"]==1 and s["frames"]==220
        yield s,title,detail


def verify(m,media=False):
    assert m["fps"]==FPS and m["card_s"]==HOLD and m["seconds"]*FPS==m["frames"]
    assert m["opening"]==list(START) and m["closing"]==list(END)
    pos=HOLD*FPS
    for (s,title,detail),item in zip(clips(),m["items"],strict=True):
        pos+=HOLD*FPS
        assert item==dict(id=s["id"],outcome=s["outcome"],sha256=s["sha256"],title=title,detail=detail,
                          source_s=[0,s["frames"]/FPS],cut_s=[pos/FPS,(pos+s["frames"])/FPS])
        pos+=s["frames"]
    assert pos+HOLD*FPS==m["frames"]
    if media:
        assert hash_file(ROOT/m["file"])==m["sha256"]


def build():
    out=ROOT/".local/cloth.mp4"
    tmp=out.with_suffix(".partial.mp4")
    writer=ff.write_frames(str(tmp),SIZE,codec="libx264",quality=None,fps=FPS,
                           output_params=["-crf","18","-threads","2","-movflags","+faststart"])
    writer.send(None)
    total=0
    items=[]
    notes=["# Releasing a free edge","","Local rough cut `.local/cloth.mp4`. Real-time playback, no audio.",
           "Every full take is a recorded repeat with its own simulation ID.",
           "Hard cuts at five-second cards. Titles and text are the draft narration.",
           "No clips at higher resolution here. See the [convergence table](../evidence/placement.md).",
           "",START[0]+" "+START[1],"",
           "| Cut s | Original ID | Source s | Result | Card |","|---|---|---|---|---|"]
    def chapter(*values):
        nonlocal total
        frame=card(*values)
        for _ in range(HOLD*FPS):
            writer.send(frame)
            total+=1
    chapter(*START)
    for s,title,detail in clips():
        assert hash_file(ROOT/s["file"])==s["sha256"]
        video=ff.read_frames(str(ROOT/s["file"]),input_params=["-threads","1"])
        info=next(video)
        assert info["size"]==SIZE and info["fps"]==FPS
        chapter(title,detail,s["outcome"].upper()+"    /    "+s["id"]+"    /    Recorded repeat")
        start=total
        for frame in video:
            writer.send(frame)
            total+=1
        assert total-start==s["frames"]
        items.append(dict(id=s["id"],outcome=s["outcome"],sha256=s["sha256"],title=title,detail=detail,
                          source_s=[0,s["frames"]/FPS],cut_s=[start/FPS,total/FPS]))
        notes.append(f"| {start/FPS:.2f}–{total/FPS:.2f} | {s['id']} | 0–{s['frames']/FPS:g} | {s['outcome']} | {detail} |")
    chapter(*END)
    writer.close()
    check=ff.read_frames(str(tmp),input_params=["-threads","1"])
    assert next(check)["size"]==SIZE and sum(1 for _ in check)==total
    m=dict(file=".local/cloth.mp4",fps=FPS,frames=total,seconds=total/FPS,card_s=HOLD,opening=list(START),
           closing=list(END),sha256=hash_file(tmp),items=items)
    verify(m)
    tmp.replace(out)
    atomic(ROOT/"evidence/cloth_cut.json",json.dumps(m,indent=2)+"\n")
    notes+=["",END[0]+". "+END[1],"",f"Duration {total/FPS:g} seconds. [Files and hashes](../evidence/cloth_cut.json).",
            "Build with `python -m scripts.cloth_cut` after verifying source media.",""]
    atomic(ROOT/"video/cloth.md","\n".join(notes))
    print(len(items),"verified full recordings",total/FPS,"s")


if __name__=="__main__":
    with Budget().reserve(60_000_000,"optional"):
        build()
