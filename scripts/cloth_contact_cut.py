"""F35b. Uninterrupted recorded spreads with separate contact and slip failures."""
from contextlib import closing
import json
import imageio_ffmpeg as ff

from robot.ledger import ROOT,hash_file,atomic
from robot.storage import Budget
from scripts.reel import SIZE,FPS,card

HOLD=5
OUT=".local/contact.mp4"
TITLES=(
    ("The cloth crossed the fingers",
     "Round tips lift a loose drop from a bare table. At 8.25 s the counter shows a crossing. The pickup has also drifted 14 mm."),
    ("A steadier lift still fails",
     "Locked rollers use the same start. Pickup drift stays below 12 mm. Watch the crossing count at 8.50 s during spreading."),
    ("More pressure samples",
     "Same rollers and drop. Denser contact samples and a faster search refresh avoid the recorded crossing. Pickup drift passes 12 mm at 6.45 s."),
    ("The final shape looks flat",
     "A different drop on a finer mesh. Coverage reaches 99.98%, but the grip drifts 12.80 mm during pickup. The same 12 mm limit applies."))
END=("Two failure modes",
     "All 16 selected tests missed a gate. Keep penetration and grip motion separate. Repeat with rounded ends and a better-settled start.",
     "Simulation   /   Guided hands   /   Development trials   /   No physical test")


def edl():
    source=json.loads((ROOT/"evidence/facefilm.json").read_text())
    n=0
    items=[]
    for entry,(title,note) in zip(source,TITLES,strict=True):
        assert entry["fps"]==FPS and entry["outcome"]=="fail" and not entry["replay"]
        start=n+HOLD*FPS
        n=start+entry["frames"]
        items.append(dict(title=title,note=note,source_s=[0.,entry["seconds"]],cut_s=[start/FPS,n/FPS],
                          check_s=start/FPS+entry["inspect_s"],
                          **{k:entry[k] for k in ("id","source","file","sha256","trace","trace_sha256","outcome")}))
    total=n+HOLD*FPS
    return dict(file=OUT,card_s=HOLD,fps=FPS,items=items,end=list(END),frames=total,seconds=total/FPS)


def verify(m,media=False):
    assert {k:v for k,v in m.items() if k!="sha256"}==edl()
    assert len(m["sha256"])==64
    if media:
        assert hash_file(ROOT/m["file"])==m["sha256"]
        for d in m["items"]:
            assert hash_file(ROOT/d["file"])==d["sha256"]
            assert hash_file(ROOT/d["trace"])==d["trace_sha256"]


def build():
    m=edl()
    output=ROOT/m["file"]
    tmp=output.with_suffix(".partial.mp4")
    if tmp.exists():
        raise FileExistsError(tmp)
    notes=["# When the grip changes under refinement","",
           "Silent 1× rough cut. Each card precedes a complete real-time",
           "recording with its own ID and directed hand motion. The tool",
           "geometry, pressure order and elapsed time are burned into each",
           "frame. The four illustrated failures come from the [16-case",
           "audit](../evidence/intrusion.md). Keep the original motion and",
           "the simulation model limitations visible together.","",
           "| Cut s | Recorded attempt | Source s | Inspect cut s | Card |",
           "|---|---|---|---:|---|"]
    n=0
    with closing(ff.write_frames(str(tmp),SIZE,codec="libx264",quality=None,fps=FPS,
                 output_params=["-crf","17","-threads","2","-movflags","+faststart"])) as enc:
        enc.send(None)
        for d in m["items"]:
            opening=card(d["title"],d["note"],f"FAILED   /   Guided hands   /   {d['id']}   /   1×")
            for _ in range(HOLD*FPS):
                enc.send(opening)
                n+=1
            assert n==round(d["cut_s"][0]*FPS) and hash_file(ROOT/d["file"])==d["sha256"]
            with closing(ff.read_frames(str(ROOT/d["file"]),input_params=["-threads","1"])) as read:
                info=next(read)
                assert info["size"]==SIZE and info["fps"]==FPS
                for frame in read:
                    enc.send(frame)
                    n+=1
            assert n==round(d["cut_s"][1]*FPS)
            notes.append(f"| {d['cut_s'][0]:.2f}–{d['cut_s'][1]:.2f} | {d['id']} | 0–{d['source_s'][1]:.2f} | "
                         f"{d['check_s']:.2f} | {d['note']} |")
        ending=card(*END)
        for _ in range(HOLD*FPS):
            enc.send(ending)
            n+=1
    assert n==m["frames"]
    with closing(ff.read_frames(str(tmp),input_params=["-threads","1"])) as check:
        assert next(check)["size"]==SIZE and sum(1 for _ in check)==n
    m.update(sha256=hash_file(tmp))
    if output.exists() and hash_file(output)!=m["sha256"]:
        dest=output.with_name("contact-"+hash_file(output)[:12]+".mp4")
        if not dest.exists():
            output.rename(dest)
        else:
            assert hash_file(dest)==hash_file(output)
    tmp.replace(output)
    verify(m,True)
    atomic(ROOT/"evidence/contact_cut.json",json.dumps(m,indent=2)+"\n")
    notes+=["",END[1],"",
            f"Local export `{m['file']}`, {m['seconds']:g} seconds at {FPS} fps. [Edit list](../evidence/contact_cut.json).",
            "Rebuild via `python -m scripts.cloth_contact_cut` after verifying",
            "the [camera records](../evidence/facefilm.json).",""]
    atomic(ROOT/"video/contact.md","\n".join(notes))
    print(n,"decoded frames",m["seconds"],"s",m["sha256"])


if __name__=="__main__":
    with Budget().reserve(100_000_000,"optional"):
        build()
