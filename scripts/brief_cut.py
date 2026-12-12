"""A short selection. Use the measured source intervals from the full assembly."""
import json

import imageio_ffmpeg as ff

from scripts.reel import SIZE,FPS,card
from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget


# Stable batch+case selection. Include failures next to the revision they motivated.
SEQUENCE=[
    ("featured",0),("featured",1),("floorfilm",0),
    ("contactfilm",6),("tickfilm",0),("tickfilm",1),
    ("standfilm",3),("standfilm",4),("contactfilm",3),
    ("padfilm",2),("padfilm",3),("cyclefilm",0),("cyclefilm",1),("cyclefilm",2),
    ("sinkfilm",2),("thirdfilm",0),("thirdfilm",1),
]


def build():
    catalog=json.loads((ROOT/"evidence/clips.json").read_text())
    source={tuple(item["id"].split("-")[:2]):item for item in catalog["clips"]}
    out=ROOT/".local/brief.mp4"
    tmp=out.with_suffix(".partial.mp4")
    writer=ff.write_frames(str(tmp),SIZE,codec="libx264",quality=None,fps=FPS,
                           output_params=["-crf","18","-threads","3","-movflags","+faststart"])
    writer.send(None)
    total=0
    items=[]
    notes=["# Short edit","","The local file is `.local/brief.mp4`. All shots show simulated",
           "motion at the original speed with a hard cut between scenes.",
           "A four-second card opens and closes the edit. Each shot has",
           "a three-second card. Times below exclude cards. No audio.",
           "These cases illustrate outcomes selected from the [assembly](edit.md).",
           "Use the complete trial groups for estimates of reliability.","",
           "| Cut s | Source ID | Source s | Outcome |","|---|---|---|---|"]
    def chapter(title,text,footer,duration):
        nonlocal total
        frame=card(title,text,footer)
        for i in range(duration*FPS):
            writer.send(frame)
            total+=1
    from scripts.reel import EDIT
    narration={(b,n):detail for b,n,title,detail in EDIT}
    chapter("Can one robot do five chores?", "We test ordinary tools, wet grips and two-handed folding with a $2,500 parts target.",
            "All motion simulated    /    Selected successes and failures",4)
    for b,n in SEQUENCE:
        clip=source[b,f"{n:04d}"]
        assert hash_file(ROOT/clip["file"])==clip["sha256"]
        frame=ff.read_frames(str(ROOT/clip["file"]))
        video=next(frame)
        assert video["size"]==SIZE and video["fps"]==FPS
        chapter(clip["title"],narration[b,n],clip["outcome"].upper()+"    /    "+clip["id"],3)
        begin,end=[round(FPS*clip[k]) for k in ("source_in","source_out")]
        start=total/FPS
        for j,p in enumerate(frame):
            if begin<=j<end:
                writer.send(p)
                total+=1
            if j>=end:
                break
        frame.close()
        assert total-round(FPS*start)==end-begin
        items.append(dict(id=clip["id"],start=start,end=total/FPS,source_in=begin/FPS,
                          source_out=end/FPS,sha256=clip["sha256"]))
        notes.append(f"| {start:.2f}–{total/FPS:.2f} | {clip['id']} | {begin/FPS:.2f}–{end/FPS:.2f} | {clip['outcome']} |")
    chapter("What a simulation leaves open","The cloth changes with mesh density. Real grip, tool fit, wear and cleaning remain unverified.",
            "Measure the loads before buying the full build.",4)
    writer.close()
    check=ff.read_frames(str(tmp))
    assert next(check)["size"]==SIZE and sum(1 for _ in check)==total
    tmp.replace(out)
    manifest=dict(file=".local/brief.mp4",fps=FPS,frames=total,seconds=total/FPS,sha256=hash_file(out),items=items)
    atomic(ROOT/"evidence/brief.json",json.dumps(manifest,indent=2)+"\n")
    notes+=["",f"Duration {total/FPS:.2f} seconds. [Files and checksums](../evidence/brief.json).",
            "Build locally with `python -m scripts.brief_cut` after verifying the full assembly.",""]
    atomic(ROOT/"video/short.md","\n".join(notes))
    print(len(items),"verified source intervals",total/FPS,"s")


if __name__=="__main__":
    with Budget().reserve(55_000_000,"optional"):
        build()
