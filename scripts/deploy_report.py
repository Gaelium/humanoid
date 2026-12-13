"""Deployment and counterbalance comparison. Keep geometry and contact evidence separate."""
from collections import Counter

import numpy as np

from robot.storage import Budget
from robot.home_layout import FULL
from robot.home_domain import CELLS
from scripts.cloth_report import E,groups,sources,style,save,plt,write_table
from scripts.home_report import label,first_event

INPUTS="neutralpose openswing roompilot flooraccess floorreturn floorwheel"
TABLES=("deployment","floordescent")
HUE=("#ac522d","#247377","#364e86")


def results(g):
    assert [len(g[n]) for n in INPUTS.split()]==[30,60,120,28,28,28]
    tables=[[],[]]
    for n in INPUTS.split():
        for i,r in enumerate(g[n]):
            m,c=r["metrics"],r["initial"]
            assert r["case"]==i and r["outcome"] in ("pass","fail")
            assert not r["interventions"] and not r["retries"]
            common=dict(batch=n,case=i,run=r["id"],mode=c["mode"],design=c["design"],
                        task=c["task"],cell=c["cell"],seed=c["seed"],room=m["room_sha256"],
                        executes=int(m["executed"]),passed=int(r["outcome"]=="pass"),
                        first=first_event(r),flags=" ".join(r["events"]),
                        collision=" ".join(m.get("interference") or []),
                        park_delta_mm=m["stops"][-1]["mm"] if m["executed"] else None)
            if n.startswith("floor"):
                fields=("return_peak_mm return_gap_mm clearance_mm closest_s wheel_mm min_nose_mm "
                        "hover_z_mm hover_mm xy_mm dock_mm tip_mm wrist_Nm wheel_slip_mm").split()
                tables[1].append(dict(common,lower=int(c.get("low_return",False)),
                                      allocation=int(c.get("allocate",False)),arm=m.get("arm"),
                                      pair=" ".join(m.get("closest_pair") or []),
                                      **{k:m.get(k) for k in fields}))
            else:
                fields=("dock_mm acquired_ms carry_fraction drift_mm end_mm heading_deg "
                        "stroke_mm tip_mm wrist_Nm wheel_slip_mm").split()
                tables[0].append(dict(common,**{k:m.get(k) for k in fields}))
    # Block pairing by task, mode, item and environment, independently of record order.
    for n,axis in (("roompilot","design"),("openswing","design"),("floorreturn","low_return"),
                   ("floorwheel","allocate"),("flooraccess","design")):
        a,b={},{}
        for r in g[n]:
            c=r["initial"]
            index=(c["task"],c["mode"],c["cell"],c["seed"])
            dst=(a if c[axis] in ("packed155",False) else b)
            assert index not in dst
            dst[index]=r["metrics"]["room_sha256"]
        assert a==b and 2*len(a)==len(g[n])
    # Re-measurement may change flags. The trajectory of the old mechanism must match.
    for i,r in enumerate(g["flooraccess"][14:]):
        m=r["metrics"]
        z=g["floorreturn"][i%7+14*(i//7)]["metrics"]
        assert m["final_sha256"]==z["final_sha256"]
    for j,r in enumerate(g["floorwheel"]):
        if not r["initial"]["allocate"]:
            assert r["metrics"]["final_sha256"]==g["floorreturn"][j+7]["metrics"]["final_sha256"]
    return tables


def select(rows,**kw):
    return [r for r in rows if all(r[k]==v for k,v in kw.items())]


def count(rows,**kw):
    return sum(r["passed"] for r in select(rows,**kw))


def plot(tables):
    style()
    x,f=tables
    fig,(left,right)=plt.subplots(1,2,figsize=(11.3,4.95))
    fig.subplots_adjust(left=.104,right=.97,top=.748,bottom=.25,wspace=.37)
    fig.text(.046,.915,"From the same stowed pose",size=19,weight="bold")
    fig.text(.046,.833,"Reference control   /   Full dynamics   /   Development rooms only",size=11)
    pilot=select(x,batch="roompilot")
    for i,(d,name) in enumerate((("packed155","Original"),("outboard155","Outboard"))):
        totals=[count(pilot,cell=k,design=d) for k in CELLS]
        b=left.barh(np.arange(4)+i*.36,totals,height=.31,label=name,color=HUE[i])
        left.bar_label(b,padding=3)
    left.set_yticks(np.arange(4)+.18,["Familiar","Item shift","Room shift","Both shifts"])
    left.set_xlim(0,15)
    left.set_xticks([0,3,6,9,12,15])
    left.invert_yaxis()
    left.set_title("Tasks completed   /   15 per cell",loc="left")
    left.legend(frameon=False,ncol=2,loc="upper left",bbox_to_anchor=(-.06,-.13))
    for i,(j,name) in enumerate(((0,"Fixed hand and stop"),(1,"Arm and base choice"))):
        z=select(f,batch="floorwheel",mode="M",allocation=j)
        right.plot(range(7),[r["wheel_mm"] for r in z],"o-",color=HUE[i],label=name)
    right.axhline(5.,ls="--",color="#71818a",lw=1.)
    right.set_xticks(range(7),["Ref","F1","F2","F3","B1","B2","B3"])
    right.set_title("Upper arm to tire and hub   /   mm",loc="left")
    right.set_ylabel("Clearance bound (mm)")
    right.legend(frameon=False,fontsize=9,ncol=2,loc="upper left",bbox_to_anchor=(-.10,-.13))
    fig.text(.046,.048,"Floor trials    •    F = familiar, B = both shifted    •    5 mm guard    •    No fabric in this test",size=10)
    save(fig,"deployment")


def report(g,tables):
    x,f=tables
    trial=select(x,batch="roompilot")
    standard=select(trial,design="packed155")
    extended=select(trial,design="outboard155")
    assert all(a["room"]==b["room"] for a,b in zip(standard,extended,strict=True))
    delta=[a["task"] for a,b in zip(standard,extended) if a["passed"]!=b["passed"]]
    assert delta==["drawer"] and count(standard)==24 and count(extended)==23
    assert sum(r["executes"] for r in trial)==96
    assert all(count(x,batch="neutralpose",mode=j)==7 for j in ("M","E"))
    assert all(count(x,batch="openswing",mode=j,design=d)==11 for j in ("M","E")
               for d in ("packed155","outboard155"))
    w=select(f,batch="floorwheel")
    new=select(w,allocation=1)
    old=select(w,allocation=0)
    lim=select(f,batch="floorreturn",lower=0)
    assert all("counter_stop" in r["flags"] for r in lim)
    out=["# G2b–f · Deployment and floor access","",
         "Retain the outboard robot with a lowered counterweight return as a development candidate. "
         "It can get a hand down to the floor. Changing columns alone did little for varied rooms. "
         "The next investment is clearance-aware approach planning and actual contact from the same stow.",
         "","![Original and revised column results and floor clearance](figures/deployment.svg)",
         "","## Deploying from one empty-handed pose","",
         "All tests include wheel travel. M uses known state. E adds encoder, timing and communication "
         "errors to the same scene and commands. In the nominal room the first stowed approach passed "
         "7/15 in each mode. Rotating the horizontal wrist outside its post recovered the drawer, cupboard, "
         "shelf and carton handoff on each robot. Both then passed 11/15 per mode. Bowl and plate rim grasps, "
         "spoon pickup and the loaded sponge stroke still failed. See the [first integrated demonstration](home.md).",
         "","## What changes with the room?","",
         "One development seed per task and stratum, all M. A pair shares the exact generated scene, "
         "including parked obstacles and clutter. The columns differ in shoulder spacing, carriage limit "
         "and modeled frame mass. Both versions still have the original counterweight here. "
         "A 0 is a failed request, including infeasible reference paths. These 60 pairs expose failure "
         "mechanisms and provide no independent reliability estimate.",
         "","| Task | Familiar | Item | Room | Both |","|---|---:|---:|---:|---:|"]
    for t in FULL:
        scores=[f"{count(standard,task=t,cell=h)} / {count(extended,task=t,cell=h)}" for h in CELLS]
        out.append(f"| {label(t)} | "+" | ".join(scores)+" |")
    out.extend(["| **Completed of 15** | "+" | ".join(f"{count(standard,cell=h)} / {count(extended,cell=h)}" for h in CELLS)+" |",
         "","Each cell gives original / outboard. The totals were 24/60 and 23/60. Only one pair "
         "changed outcome. The outboard upper arm hit the drawer front during withdrawal. Both "
         "machines had 12 infeasible starts each. The other 96 attempts passed 47 times. "
         "The original arm or wrist hit a side return on four cases, a shelf overhead on three "
         "and a neighboring canister on three. The first unexpected contact can precede the "
         "20 ms collision gate. The [attempt table](deployment.csv) keeps both.",
         "","## Why reaching the floor needed a second change","",
         "Use the same empty robot, one nominal and six varied floor requests per mode. The near "
         "edge is a known coordinate. The active fingers approach the top of a sock-sized volume, "
         "pause and raise 68 mm. **No cloth is present in this access test.** The original lift "
         "misses the nominal carriage height by 42 mm. All 14 original paths are infeasible.",
         "",
         "The extended columns admit all 14 paths but the return slide hits its stop. "
         f"The worst hover error was {max(r['hover_mm'] for r in lim):.2f} mm. "
         "A 1,630 mm sum with a 1,410 mm ceiling limits the lift to 220 mm, even with "
         "170 mm in the joint specification. Move the cable attachment 190 mm and lower "
         "the return range to 130–1,280 mm. The old and new limits use identical motor laws.",
         "","**Distance correction.** G2d reported spurious zero carriage gaps for two "
         "parallel boxes. The exact aligned box distance gives 15 mm to the deck and "
         "13 mm to the tie at the low stop. G2e reproduces all 14 original outboard end "
         "state hashes. Keep those earlier flags for provenance. The counterweight stop "
         "and missed height are real model constraints independent of that query.",
         "","| Outboard floor comparison | M of 7 | E of 7 | Worst hover error | Smallest width bound |",
         "|---|---:|---:|---:|---:|"])
    for name,rows in (("Original return",lim),("Lower return",select(f,batch="floorreturn",lower=1)),
                      ("Add tire width check",old),("Select arm and stop",new)):
        width="—" if rows[0]["wheel_mm"] is None else f"{min(r['wheel_mm'] for r in rows):.2f} mm"
        out.append(f"| {name} | {count(rows,mode='M')} | {count(rows,mode='E')} | "
                   f"{max(r['hover_mm'] for r in rows):.2f} mm | {width} |")
    changes=Counter((a["passed"],b["passed"]) for a,b in zip(old,new,strict=True))
    assert all(a["room"]==b["room"] and a["mode"]==b["mode"] for a,b in zip(old,new))
    out.extend(["",f"Arm and stop selection recovered {changes[0,1]} attempts and lost {changes[1,0]}. "
                f"It used B {sum(r['arm']=='b' for r in new)} times and changed the stop "
                f"{sum(bool(r['park_delta_mm']) for r in new)} times. "
                "The 2 mm approach gate includes execution errors. The 5 mm guard includes an assumed "
                "54 mm tire width and the modeled hub. A negative value rejects a path on the clearance "
                "bound. It does not measure rubber deformation. The rolling contact remains spherical. "
                "See [dimensions, costs and limits](../hardware/access.md) and [individual traces and flags](floordescent.csv).",
                "","## Replay","",f"`python -m robot.run replay {new[0]['run']}` repeats the first selected "
                f"approach. `python -m robot.run replay {old[8]['run']}` repeats the E tire conflict. "
                "Run `python -m scripts.deploy_report` after the six archived batches. The source table's "
                "numerical column counts shared solver-integrity flags. Inspect deep-contact events separately.",
                "",*sources(g)])
    return "\n".join(out)+"\n"


def main():
    with Budget().reserve(25_000_000):
        g=groups(INPUTS)
        tables=results(g)
        notes=report(g,tables)
        for name,t in zip(TABLES,tables,strict=True):
            write_table(E/(name+".csv"),t)
        plot(tables)
        (E/"deployment.md").write_text(notes)


if __name__=="__main__":
    main()
