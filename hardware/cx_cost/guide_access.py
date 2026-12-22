"""CAD-only access for the matched slide pair and candidate mounting envelopes."""
import json
import os
from pathlib import Path
import re
import sys

from hardware.cx_gripper.build import ROOT,check,digest
from . import guide_fit as fit,guide_option as proposal

BASE = ROOT/".local/fit/cxguide02"
REFERENCE = "cccebe5213a4308fbd53e9e667db1a34ae114f001f5afa0c72ea75a9860e1b16"


def reference():
    a = ROOT/"hardware/cx_cost/guide-fit.json"
    b = fit.OUT/"study01/check.json"
    check(digest(a)==digest(b)==REFERENCE,"Expected original dry fit")
    prior = json.loads(a.read_bytes())
    check(not prior["approved"] and not prior["any_overlap"],"Unexpected guide result")
    for f,h in prior["sources"].items():
        check(digest(ROOT/f)==h,f)
    files = ["hardware/cx_cost/"+name for name in ("guide_access.py","guide-access.md")]
    return dict(prior=REFERENCE,files={f:digest(ROOT/f) for f in files})


def stack():
    high = fit.CLAMP
    depths = []
    for y in sorted({y for y,z in proposal.FASTEN}):
        t = high-fit.FACE-(.3 if y<0 else 0.)
        for length in (5.,6.):
            projection = length-t
            depths.append(dict(row_mm=y,thickness_mm=round(t,3),length_mm=length,
                               projection_mm=round(projection,3),nominal_bottom_mm=round(3.-projection,3)))
    z = sorted({z for y,z in proposal.FASTEN})
    check(len(z)==2 and z[0]<z[1]<0 and len(depths)==6,"Pattern")
    return dict(depths=depths,nominal_head_mm=5.6,counterbore_mm=6.1,
                top_edge_mm=round(-.12-z[1]-2.8,4),rear_tab_mm=round(z[0]+21.2-2.8,4),
                front_access_radial_mm=round(3.05-2.8,4),shank_radial_mm=round(1.6-1.5,4),
                max_iso_access_radial_mm=round(3.05-6.72/2,4))


def screen():
    from hardware.cad import parts as p,inspect_fit as test
    import numpy as np
    check(p.cq.__version__=="2.6.1" and test.EPS==.001,"CAD engine")
    slides = [f"{i}_{k}" for i in range(2) for k in ("block","rail")]
    rails = ["yoke","spine","axle",*slides]
    bodies = rails+[f"{i}_{k}" for i in range(2) for k in ("rack","stem")]
    cores,skins = [[f"{i}_{k}" for i in range(2)] for k in ("core","skin")]
    record = []
    for q in (0.,52.):
        items,_ = fit.pose(q,0.,0.)
        names = {o.name:o for o in items}
        check(len(names)==len(items)==41,"Assembly mismatch")
        bounds = {k:test.bounds(v) for k,v in names.items()}
        def sweep(group,key,body,parts):
            box = body.BoundingBox()
            u,v = np.array([box.xmin,box.ymin,box.zmin]),np.array([box.xmax,box.ymax,box.zmax])
            hits = {}
            pairs = 0
            check(body.isValid() and body.Volume()>0.,"Invalid tool")
            for k in parts:
                a,b = bounds[k]
                if np.any(np.minimum(b,v)<=np.maximum(a,u)):
                    continue
                pairs += 1
                common = test.overlap(names[k].body,body)
                check(np.isfinite(common) and common>=0.,"Overlap failed")
                if common>test.EPS:
                    hits[k] = round(common,7)
            record.append(dict(group=group,site=key,opening_mm=2*q,tested=len(parts),
                               intersections=pairs,hits_mm3=hits))
        for i,sign in enumerate((1,-1)):
            def fixed(body):
                return p.mirror(body,sign)
            def carried(body):
                return fixed(p.shift(body,q))
            for j,(y,z) in enumerate(proposal.MOUNTS):
                site = f"{i}-{j}"
                sweep("rail",site,fixed(p.cylinder(fit.BASE+2.,160.,2.95,y,z)),rails)
                if not i and not j and q==52.:
                    sweep("positive",site,fixed(p.cylinder(fit.BASE+2.,160.,3.1,y,z)),rails)
            if q==0.:
                continue
            for j,(y,z) in enumerate(proposal.FASTEN):
                site = f"{i}-{j}"
                x = fit.CLAMP-(.3 if y<0 else 0.)
                nominal = carried(p.cylinder(x,180.,2.8,y,z))
                sweep("carriage",site,nominal,bodies)
                sweep("pads_present",site,nominal,cores+skins)
                sweep("wide_envelope",site,carried(p.cylinder(x,180.,3.36,y,z)),bodies)
                cone = p.cq.Solid.makeCone(1.5,2.8,1.3,(x-1.3,y,z),p.A)
                stud = p.cylinder(fit.FACE,x-1.3,1.5,y,z)
                sweep("seat",site,carried(stud.fuse(cone)),bodies)
            for j,y in enumerate(p.BOLTS):
                sweep("rack",f"{i}-{j}",carried(p.z_bore(fit.TOOTH,y,-65.,2.5,40.8)),bodies)
            for j,z in enumerate((-11.,11.)):
                sweep("sleeve",f"{i}-{j}",carried(p.y_bore(130.,-55.,z,2.8,56.)),bodies+cores)
    summary = {}
    for k in sorted({r["group"] for r in record}):
        rows = [r for r in record if r["group"]==k]
        sites = sorted({r["site"] for r in rows})
        blocked = [s for s in sites if all(r["hits_mm3"] for r in rows if r["site"]==s)]
        summary[k] = dict(calls=len(rows),sites=len(sites),blocked=blocked,
                          collisions=sum(bool(r["hits_mm3"]) for r in rows))
    positive, = [r for r in record if r["group"]=="positive"]
    check(positive["hits_mm3"].get("0_rail",0.)>test.EPS,"Missed intentional tool collision")
    check(summary["rail"]["calls"]==24 and summary["rail"]["sites"]==12 and
          summary["carriage"]["sites"]==summary["seat"]["sites"]==12,"Missing access")
    needed = ("rail","carriage","seat","rack","sleeve")
    return dict(cadquery=p.cq.__version__,threshold_mm3=test.EPS,summary=summary,
                nominal_access=all(not summary[k]["blocked"] for k in needed),
                stack=stack(),observations=record,approved=False,fabrication=False)


if __name__=="__main__":
    from cx import cool
    args = sys.argv[1:]
    check(os.sched_getaffinity(0)=={28} and os.getpriority(os.PRIO_PROCESS,0)==15
          and os.environ.get("CUDA_VISIBLE_DEVICES")=="" and Path(sys.prefix)==ROOT/".local/cad"
          and re.fullmatch("access[0-9]{2}",args[-1]),"Use the isolated CAD environment")
    if len(args)==1:
        cool.MODULES += ("hardware.cx_cost.guide_access",)
        sys.argv[1:] = ["--light","hardware.cx_cost.guide_access","checked",*args]
        cool.main()
    else:
        target = BASE/args[-1]
        check(args==["checked",args[-1]] and target.resolve()==target and not target.exists(),"New study")
        src = reference()
        target.mkdir(parents=True,mode=0o700)
        report = screen()
        check(reference()==src,"Input changed")
        with (target/"access.json").open("x") as f:
            json.dump(dict(report,sources=src),f,allow_nan=False,indent=2,sort_keys=True)
        print(report["summary"],report["nominal_access"])
