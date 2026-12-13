"""G6 edit decisions for the current robot and shared misses. Local film only."""
import json

from robot.ledger import ROOT
from scripts.home_cut import FPS,render,check,footer
from scripts.reel import card

INDEX=ROOT/"evidence/twin_cut.json"
OUT=".local/twin.mp4"
INTRO=("One robot at home",
       "Watch the two arms open a drawer, remove a loose block and turn a cup without a reset. The target poses are known. Only contact moves the objects.",
       "4 kHz simulation   /   Original speed   /   One machine across all tests")
OUTRO=("What still gets in the way",
       "14 of 15 nominal actions passed in each mode. On 60 varied starts, 49 passed in both. Two shelves were out of reach. Clutter, slip, wiping and placement cost nine more.",
       "Development trials   /   Known scenes   /   Physical validation pending")

# Index in twinfilm, task, mode, outcome, begin and end in s. Full first sequence.
CUTS=(
    (0,None,"E","pass",0.,None,"One kitchen, three actions",
     "The drawer stays open. Arm B takes the block. Arm A then turns the cup. No reset or retry."),
    (5,"spoon","E","pass",8.,18.6,"A thin handle",
     "The tips close on the stem and lift the spoon 83 mm. Modeled table clearance is only 0.4 mm."),
    (3,"bowl","E","pass",9.25,22.5,"Two hands on a rim",
     "Both wrists tilt to the bowl. Support load rises 8.34 N above its weight during closure."),
    (4,"plate","E","pass",10.,22.8,"A plate in the open",
     "Both hands reorient the plate and set it down within 2 mm of the target."),
    (16,"plate","M","fail",8.6,18.5,"A plate next to a canister",
     "Even with exact poses the jaw hits a canister. Excess load reaches 65 N during descent."),
    (11,"handoff","E","pass",14.8,25.3,"Passing a carton",
     "Both hands share the load for the 150 ms check. The open donor rises clear of the receiver."),
    (13,"sink","E","pass",8.25,19.5,"Inside a dry sink",
     "The empty cup rises 228 mm. The wrist clears the rim and sets the cup on the drainboard."),
    (17,"rack","M","pass",7.5,21.25,"A different rack and vessel",
     "A second approach to a confined space. The vessel rises 232 mm without a detected strike."),
    (7,"scrubber","E","fail",13.75,22.45,"A rigid sponge proxy",
     "Only 17 mm of the wipe stays inside the 2–18 N load window. The minimum is 120 mm."),
    (15,"palmbrush","E","pass",13.75,22.45,"A handled brush",
     "The same hands achieve 214 mm in the load window. Neither dry test measures cleaning."),
)


def edit():
    files={"twinfilm":json.loads((ROOT/"evidence/twinfilm.json").read_text())}
    segments=[]
    i=5*FPS
    for j,task,mode,outcome,lo,hi,title,caption in CUTS:
        src=files["twinfilm"][j]
        assert src["input_mode"]==mode and src["outcome"]==outcome and not src["replay"]
        assert task is None and src["source"].startswith("twintray-") or src["task"]==task
        a,b=round(lo*FPS),src["frames"] if hi is None else round(hi*FPS)
        assert src["fps"]==FPS and 0<=a<b<=src["frames"]
        item=dict(batch="twinfilm",index=j,id=src["id"],mode=mode,outcome=outcome,source=src["source"],
                  sha256=src["sha256"],in_frame=a,out_exclusive=b,at_frame=i,title=title,caption=caption,
                  continuous=a==0 and b==src["frames"])
        footer(item)
        segments.append(item)
        i+=b-a
    assert segments[0]["continuous"] and segments[0]["out_exclusive"]==1258
    return files,dict(file=OUT,frames=i+7*FPS,fps=FPS,segments=segments,opening=5,closing=7,
                      intro=list(INTRO),outro=list(OUTRO))


def verify(result,media=False):
    check(result,media,edit)


if __name__=="__main__":
    render(edit,INDEX,INTRO,OUTRO)
