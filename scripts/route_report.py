"""G4 and G5a–b. Permanent paired development table. No unseen performance claim."""
from collections import Counter
import json

import numpy as np

from robot.storage import Budget
from robot.home_domain import CELLS
from robot.home_layout import FULL
from scripts.cloth_report import E,groups,sources,style,save,plt,write_table
from scripts.home_report import first_event,label
from scripts.deploy_report import select,count

INPUTS="roompilot roomroute stowroute shortrooms shortstow routefilm"
DESIGNS=("Original","Outboard","Return","Routes","Thin ends")


def entry(r,group):
    c,m=r["initial"],r["metrics"]
    has=m["executed"]
    path=m["stops"][m.get("selected",-1)] if has else {}
    check=path.get("screen",{})
    fields=("acquired_ms carry_fraction drift_mm end_mm tilt_deg dock_mm open_result "
            "tip_mm rise_mm heading_deg wheel_slip_mm wrist_Nm stroke_mm free").split()
    return dict(program=group,task=c["task"],mode=c["mode"],cell=c["cell"],seed=c["seed"],
                room=m["room_sha256"],run=r["id"],passed=int(not r["events"]),executed=int(has),
                tested=len(m["stops"]),stop_mm=path.get("mm"),primary=path.get("arm","a" if has else None),
                adaptation=int(path.get("fit",False)) if has else None,screen_mm=check.get("mm"),
                screen_pair=" ".join(check.get("pair") or []),seconds=m["time_s"] if has else None,
                flags=" ".join(r["events"]),first=first_event(r),
                contact=" ".join(m.get("interference") or []),**{k:m.get(k) for k in fields})


def results(g):
    assert [len(g[k]) for k in INPUTS.split()]==[120,120,30,60,30,6]
    rows=[]
    raw=[g["roompilot"][:60],g["roompilot"][60:],g["roomroute"][:60],g["roomroute"][60:],g["shortrooms"]]
    for block,labels in ((raw,DESIGNS),([g["stowroute"],g["shortstow"]],DESIGNS[-2:])):
        for paired in zip(*block,strict=True):
            out=[entry(r,name) for r,name in zip(paired,labels,strict=True)]
            assert len({(v["room"],v["cell"],v["mode"],v["seed"],v["task"]) for v in out})==1
            assert all(not r["retries"] and not r["interventions"] for r in paired)
            for field in ("stop_mm","primary","adaptation","executed","seconds"):
                assert out[-2][field]==out[-1][field]
            rows.extend(out)
    return rows


def panel(rows):
    style()
    shifted=[r for r in rows if r["cell"]!="nominal"]
    x=np.array([[count(shifted,program=name,task=k) for name in DESIGNS] for k in FULL])
    f,(a,b)=plt.subplots(1,2,figsize=(11.4,6.9),gridspec_kw=dict(width_ratios=[1.25,1.]))
    f.subplots_adjust(left=.157,right=.966,top=.79,bottom=.16,wspace=.25)
    f.text(.045,.93,"Which change recovered the task?",fontsize=18,weight="bold")
    f.text(.045,.866,"Matched development requests   /   15 actions × 4 room and item combinations   /   Reference control",fontsize=11)
    from matplotlib.colors import ListedColormap
    a.imshow(x,vmin=0.,vmax=4.,aspect="auto",
             cmap=ListedColormap(["#f6e6dd","#e7e9df","#a7d5ce","#57a39b","#135b5a"]))
    a.set_yticks(range(len(FULL)),map(label,FULL))
    a.set_xticks(range(5),["Original","Wider","Return","Routes","Thin"])
    a.tick_params(top=False,bottom=False,labeltop=True,labelbottom=False,length=0,pad=7)
    for i,row in enumerate(x):
        for j,n in enumerate(row):
            a.text(j,i,n,ha="center",va="center",weight="bold",color="white" if n>2 else "#173842")
    a.spines["bottom"].set_visible(False)
    a.spines["left"].set_visible(False)
    for j,total in enumerate(x.sum(axis=0)):
        a.text((.5+j)/5,-.047,f"{total}/60",ha="center",va="center",transform=a.transAxes,weight="bold")
    b.set_title("Successes by change in setting",loc="left",pad=9)
    for i,(program,color) in enumerate(zip(DESIGNS[2:],["#96a6b1","#486396","#117369"])):
        y=np.arange(4)+i*.245
        v=[count(shifted,program=program,cell=t) for t in CELLS]
        bars=b.barh(y,v,height=.21,color=color,label=program)
        b.bar_label(bars,padding=3)
    b.invert_yaxis()
    b.set_xlim(0,15)
    b.set_xticks([0,5,10,15])
    b.set_yticks(np.arange(4)+.245,["Familiar","Item","Room","Both"])
    b.legend(loc="lower right",frameon=False,fontsize=9)
    f.text(.045,.047,"Steps accumulate from left to right. The last two columns use the same chosen arms, stops and transfer commands.",size=10)
    save(f,"routes")


def report(g,rows):
    shifted=[r for r in rows if r["cell"]!="nominal"]
    blocks=[select(shifted,program=name) for name in DESIGNS]
    assert [count(block) for block in blocks]==[24,23,24,32,34]
    for name in DESIGNS[-2:]:
        for mode in "ME":
            assert count(rows,program=name,cell="nominal",mode=mode)==11
    out=["# G4a and G5a–b · Route and hand comparison","",
         "A change of approach recovered eight tasks on the same outboard frame. "
         "A smaller fingertip radius added two spoon pickups. Both gains with the new ends "
         "involved the same shifted utensil in two layouts. Keep a second approach to the "
         "straight handle and a physical comparison ahead of further hand investment.",
         "","![Changes in the same 60 requests](figures/routes.svg)",
         "","## Same 60 development requests","",
         "Single seed 610420. Each task appears in a familiar setting, with an item change, "
         "a room change and both together. The M controller has accurate state. All starts count, "
         "including infeasible paths. Nominal E adds control and sensing errors. These figures "
         "show regressions on previously seen cases. They are not a held-out reliability estimate.",
         "","| Change in order | Executed | Passed | Gained | Lost | Familiar | Item | Room | Both |",
         "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    previous=None
    for name,block in zip(DESIGNS,blocks,strict=True):
        delta=Counter((a["passed"],b["passed"]) for a,b in zip(previous or block,block))
        counts=" | ".join(str(count(block,cell=k)) for k in CELLS)
        out.append(f"| {name} | {sum(r['executed'] for r in block)} | {count(block)} | "
                   f"{delta[0,1]} | {delta[1,0]} | {counts} |")
        previous=block
    base,routes,thin=blocks[-3:]
    assert sum(x["tested"] for x in routes)==235
    assert sum(x["primary"]=="b" for x in routes)==5
    assert sum(bool(x["stop_mm"]) for x in routes)==13
    clear=[x for x in routes if x["executed"] and not x["screen_pair"]]
    assert len(clear)==41 and sum("collision" in x["flags"] for x in clear)==4
    assert Counter(r["task"] for a,r in zip(base,routes) if r["passed"] and not a["passed"])==dict(
        block=2,cupboard=4,cup=1,palmbrush=1)
    out+=["","Each row adds the indicated change. The first two versions use the [G2 comparison](deployment.md). "
          "The third uses the lower return. It also recovers the lost drawer in this one room. "
          "The last two rows use the same arms, parking stops, adaptation flags and program times on "
          "all 60 requests. Both preserve 11/15 nominal passes in M and E. [All scores and first contacts](routes.csv).",
          "","## What actually helped","",
          "The planner tried 235 paths, taking the first feasible clear candidate or the least intrusive "
          "feasible option for simulation. Of the 55 attempts reaching dynamics, 13 changed parking stop "
          "and five assigned the task to arm B. All four cupboard requests, two blocks, one cup and one "
          "palm brush gained. For one block, moving the grip along the object and using 17 mm of a 25 mm "
          "placement tolerance kept the finger away from a neighboring canister. The goal itself stayed fixed.",
          "","The static sweep excludes the motion of a free article and samples up to 75 ms apart. "
          "Four of 41 nominally clear reference paths still encountered a collision. "
          "A detected obstruction may still be attempted in simulation, with failure retained. "
          "No clearance result authorizes physical motion.",
          "","## One smaller radius","",
          "In the [passive comparison](../hardware/surface.md), each R2 end retains the inner plane "
          "and the 64 mm strip. Its 4 mm thick terminal replaces the R8 semicircle. "
          "With the same density the modeled tip drops from 65.00 to 59.32 g. "
          "Both installed versions cleared four sampled dry CAD poses. The guide bores in the manual "
          "pair have 0.25 mm radial clearance by construction. [CAD metrics](../hardware/cad/surface.json) "
          "and [dimensioned guide](figures/surface_pair.svg). The covers and thin cores have no physical validation.",
          "","R2 gained the shifted spoon in both rooms. On the nominal spoon M trial it raised the article "
          "70.85 mm and finished 0.84 mm from goal but slipped 10.69 mm against an 8 mm gate. "
          "Neither end solves every material or shape. No change in binary outcome was observed for any "
          "other task in these development rooms. Stiffness, soil, wet traction and peel remain unknown.",
          "","## Six continuous attempts","",
          "The [recording manifest](routefilm.json) points to local 20 Hz originals. "
          "All 2,626 frame times, assets, source events, end states and metrics matched. "
          "Each row here denotes one uninterrupted simulation. The task's reference state is known.",
          "","| Clip | Task | Route choice | Seconds | Outcome | First contact outside the task | Tip margin, mm |",
          "|---|---|---|---:|---|---|---:|"]
    for j,r in enumerate(g["routefilm"]):
        m=r["metrics"]
        hit=" to ".join(m["interference"] or []) or "—"
        out.append(f"| {r['id']} | {label(r['initial']['task'])} | {('Off','On')[j%2]} | "
                   f"{m['time_s']:.2f} | {r['outcome']} | {hit} | {m['tip_mm']:.2f} |")
    out.extend(["","The cupboard opened 31.94° using the second arm. Both shelf trials "
                "failed on overhead interference. The alternate shelf approach made the wheel load "
                "margin worse, reaching 12.46 mm even with a small final jar error. Stop treating "
                "the shelf as reachable based on height alone.",
                "",f"Replay `python -m robot.run replay {g['roomroute'][94]['id']}`. "
                "Regenerate tables using `python -m scripts.route_report`. "
                "The recording repeats do not contribute independent scores. The numerical column "
                "uses the shared solver flags. Inspect the event list for deep penetration and wheel unload.",
                "",*sources(g)])
    return "\n".join(out)+"\n"


if __name__=="__main__":
    with Budget().reserve(25_000_000):
        groups_in=groups(INPUTS)
        rows=results(groups_in)
        notes=report(groups_in,rows)
        write_table(E/"routes.csv",rows)
        panel(rows)
        (E/"routes.md").write_text(notes)
