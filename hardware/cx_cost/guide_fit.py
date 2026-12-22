"""Dry dimensional model of an alternate guide pair. No fabrication outputs."""
from functools import lru_cache
import json
import os
from pathlib import Path
import re
import sys

from hardware.cx_gripper.build import ROOT, check, digest, read_step
from . import guide_option as proposal
from robot.jaw_guide import AXIS, BASE, TOOTH

OUT = ROOT/".local/fit/cxguide01"
OPT = proposal.OPTION
FACE = BASE+OPT.height
CLAMP = FACE+3.
LOW = -OPT.track


def rail(p):
    # MNNXL9 on its own MN9 guideway. Six counterbored attachment holes.
    body = p.box((BASE,OPT.rail_start,LOW-4.5),(BASE+5.5,75.,LOW+4.5))
    body = p.hole_pattern(body,BASE-.1,BASE+5.6,proposal.MOUNTS,1.75)
    return p.hole_pattern(body,BASE+2.,BASE+5.6,proposal.MOUNTS,3.)


def bearing(p):
    # Nominal carriage with wipers. The internal rail relief is a keepout assumption.
    start = OPT.center-OPT.length/2
    body = p.box((BASE+2.,start,LOW-10.),(FACE,start+OPT.length,LOW+10.))
    blank = p.box((BASE-.1,start-1.,LOW-4.6),(BASE+5.6,start+OPT.length+1.,LOW+4.6))
    return p.hole_pattern(body.cut(blank),FACE-3.,FACE+.5,proposal.FASTEN,1.25)


def spine(p):
    body = p.box((104.4,-75.,-17.),(BASE,75.,17.))
    holes = [(s*y,s*z) for y,z in proposal.MOUNTS for s in (-1,1)]
    body = p.hole_pattern(body,104.,109.,holes,1.25)
    body = p.hole_pattern(body,104.,109.,[(AXIS,0.)],2.)
    through = [(y,z) for y in (-71.,71.) for z in (-4.,4.)]
    body = p.hole_pattern(body,104.,109.,through,1.65)
    return p.hole_pattern(body,105.25,109.,through,3.)


def bracket(p):
    # Extend the web behind the old first row, recess the rear seats away from the
    # opposite jaw and keep the original seat, rack tab and pad datum unchanged.
    web = p.box((FACE,-24.,-24.2),(CLAMP,17.,-.12))
    web = web.cut(p.box((CLAMP-.3,-24.1,-25.),(CLAMP+.1,.1,.1)))
    tab = p.box((96.1,-12.5,-24.2),(CLAMP,14.5,-21.2))
    stem = p.box((CLAMP,5.,-19.),(134.,17.,19.))
    b = web.fuse(tab,stem).clean()
    for y in p.BOLTS:
        b = b.cut(p.z_bore(TOOTH,y,-25.,1.35,4.),
                  p.cq.Solid.makeCone(2.6,1.35,1.25,(TOOTH,y,-24.2),p.C))
    b = p.hole_pattern(b,FACE-.1,CLAMP+.1,proposal.FASTEN,1.6)
    for y,z in proposal.FASTEN:
        high = CLAMP if y>0. else CLAMP-.3
        b = b.cut(p.cq.Solid.makeCone(1.6,2.8,1.2,(high-1.2,y,z),p.A))
        if y > 0:
            b = b.cut(p.cylinder(CLAMP,134.5,3.05,y,z))
    for z in (-11.,11.):
        b = b.cut(p.y_bore(130.,4.9,z,1.25,9.1))
    return b.clean()


@lru_cache(maxsize=1)
def fresh():
    from hardware.cad import parts,surface_pair
    core,skin = surface_pair.installed(2)
    return dict(rail=rail(parts),block=bearing(parts),stem=bracket(parts),
                spine=spine(parts),core=core,skin=skin)


def pose(q,twist,travel):
    from hardware.cad import parts as p
    check(0 <= q <= 54. and abs(travel) <= 3.5 and abs(twist) <= .30,"Outside G7 checks")
    items = p.assembly(q,twist,True,travel)
    new = fresh()
    grams = 0.
    for obj in items:
        if obj.name == "spine":
            old = obj.weight()
            obj.body = p.shift(new["spine"],travel)
        elif obj.name[:2] in ("0_","1_") and obj.name[2:] in new:
            name = obj.name[2:]
            sign = 1-2*int(obj.name[0])
            old = obj.weight()
            body = new[name] if name == "rail" else p.shift(new[name],q)
            obj.body = p.shift(p.mirror(body,sign),travel)
            if name == "rail":
                obj.mass_g = (75.-OPT.rail_start)*OPT.rail_g_m*.001
            if name == "block":
                obj.mass_g = OPT.block_g
            if name in ("skin","core"):
                continue
        else:
            continue
        grams += obj.weight()-old
    return items,grams


def build(target):
    from hardware.cad import inspect_fit,parts
    check(target.resolve() == target and not target.exists(),"Use a new local study")
    target.mkdir(mode=0o700,parents=True)
    check(parts.cq.__version__ == "2.6.1","Use the pinned CAD engine")
    poses,models = [],{}
    for q,twist,travel in ((0.,0.,0.),(18.,-.30,-3.5),(46.,.30,3.5),(52.,0.,0.),(54.,0.,-3.5)):
        items,grams = pose(q,twist,travel)
        review = inspect_fit.check(items)
        change = {k:v for k,v in review.items() if k != "parts"}
        change.update(opening_mm=2*q,twist=twist,carrier_mm=travel,nominal_added_g=grams,
                      bodies=len(items))
        poses.append(change)
        print("Dry projection",change,flush=True)
        if q in (0.,52.) and not review["overlap_mm3"]:
            # Export only an interface reference. No fabrication dimensions or motor files.
            name = f"jaw_{int(2*q)}.step"
            group = [(x.name,x.body) for x in items if x.name == "spine" or
                     (x.name[:2] in ("0_","1_") and x.name[2:] in (*fresh(),"rack"))]
            check(len(group)==13,"Incomplete assembly")
            models[name] = read_step(target/name,group)
    # Verify the contact screen can detect the original 100 mm rail mismatch
    # when the 50 mm carriage is installed with its original centerline.
    check(2*25.+54. > 100. and 75.-(54.+OPT.center+25.) == 3.,"Missed overtravel")
    # Positive control. A 1 mm offset toward the rack must cause solid overlap.
    v = inspect_fit.overlap(fresh()["stem"],fresh()["block"].translate((0.,0.,-1.)))
    check(v>inspect_fit.EPS,"Overlap sensitivity")
    evidence = dict(poses=poses,step=models,negative_control_mm3=v,
                    any_overlap=any(p["overlap_mm3"] for p in poses),
                    load=proposal.results(),fabrication=False,approved=False)
    files = ("hardware/cx_cost/guide_fit.py","hardware/cx_cost/guide_option.py",
             "hardware/cx_cost/hand_fit.py","robot/jaw_guide.py","hardware/cad/parts.py",
             "hardware/cad/inspect_fit.py","hardware/cad/surface_pair.py","hardware/cx_gripper/build.py")
    evidence.update(sources={f:digest(ROOT/f) for f in files},cadquery=parts.cq.__version__)
    with (target/"check.json").open("x") as out:
        json.dump(evidence,out,sort_keys=True,indent=2,allow_nan=False)


if __name__ == "__main__":
    from cx import cool
    args = sys.argv[1:]
    check(os.sched_getaffinity(0) == {28} and os.getpriority(os.PRIO_PROCESS,0) == 15
          and os.environ.get("CUDA_VISIBLE_DEVICES") == "" and Path(sys.prefix) == ROOT/".local/cad"
          and re.fullmatch(r"study[0-9]{2}",args[-1]),"Isolated CAD environment required")
    if len(args) == 1:
        cool.MODULES += ("hardware.cx_cost.guide_fit",)
        sys.argv[1:] = ["--light","hardware.cx_cost.guide_fit","checked",*args]
        cool.main()
    else:
        check(args == ["checked",args[-1]],"Unexpected arguments")
        build(OUT/args[-1])
