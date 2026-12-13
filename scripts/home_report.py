"""G1a–f. Derive task gates, rate discrepancies and continuous-state checks."""
import math

import numpy as np

from robot import home_layout as layout
from robot.storage import Budget
from scripts.cloth_report import groups,write_table,sources,style,save,E,plt

INPUTS="homepilot homerevisit homeclock homeexec kitchen trayclear traytip"
TABLES=("home","homeclock","homechain")
RIGID=INPUTS.split()[:4]
STAGES={"Dock":{"park","disturb"},"Acquire":{"acquire"},"Carry":{"lift","slip","pair","shared"},
        "End state":{"place","open","stable","reorient","work"},"Release":{"release"}}
TASK=set.union(*STAGES.values())
LABELS=dict(palmbrush="Palm brush",scrubber="Sponge",sink="Basin extraction",rack="Rack extraction",
            shelf="Shelf jar",block="Small block",bin="Two-hand bin",handoff="Carton handoff")


def label(k):
    return LABELS.get(k,k.title())


def first_event(r):
    if not r["events"]:
        return ""
    return min(r["events"],key=r["event_s"].get)


def chosen(g):
    # Same inputs as E, differing only in their use of the estimated state.
    ref=g["homeclock"][:15].copy()
    high=g["homeclock"][15:].copy()
    j=layout.FULL.index("handoff")
    ref[j],high[j]=g["homeexec"][:2]
    control=g["homeexec"][2:]
    for k,a,b,c in zip(layout.FULL,ref,high,control,strict=True):
        assert a["initial"]["task"]==k and a["mode"]=="M"
        assert b["initial"]==dict(a["initial"],dt=.000125)
        assert c["initial"]==dict(a["initial"],mode="E")
        assert a["assets_sha256"]==c["assets_sha256"]
        assert all(r["interventions"]==r["retries"]==0 for r in (a,b,c))
    return ref,high,control


def scores(r,selected):
    m=r["metrics"]
    events=set(r["events"])
    first=first_event(r)
    c=r["initial"]
    info=dict(id=r["id"],batch=r["batch"],task=c["task"],mode=r["mode"],rate_Hz=round(1/c["dt"]),
              selected=int(r["id"] in selected),outcome=r["outcome"],first=first,at_s=r["event_s"].get(first),
              flags=" ".join(r["events"]),pair=" ".join(m["interference"] or []),
              duration=m["program"]["time_s"])
    info.update({k:int(not events.intersection(f)) for k,f in STAGES.items()})
    info["Machine"]=int(not events-TASK)
    assert (min(info[k] for k in (*STAGES,"Machine"))==1)==(r["outcome"]=="pass")
    keys="dock_mm prior_mm acquired_ms carry_fraction overlap_ms rise_mm drift_mm open_result stroke_mm"
    keys+=" peak_scrub_N end_mm heading_deg tilt_deg retreat_mm duty_ratio wrist_Nm tip_mm wheel_slip_mm"
    info.update({k:m[k] for k in keys.split()})
    return info


def compare(a,b):
    x,y=a["metrics"],b["metrics"]
    same=set(a["events"])==set(b["events"])
    delta=math.dist(x["xyz_mm"],y["xyz_mm"])
    drift=abs(x["drift_mm"]-y["drift_mm"])
    heading=abs(x["heading_deg"]-y["heading_deg"])
    travel=abs(x["open_result"]-y["open_result"])
    gate=(same and delta<=5. and drift<=1. and heading<=2. and
          travel<=(2. if a["initial"]["task"]=="cupboard" else 5.))
    return dict(task=a["initial"]["task"],lower=a["id"],higher=b["id"],flags_match=same,
                drift_change_mm=round(drift,5),position_change_mm=round(delta,5),
                yaw_error_change_deg=round(heading,5),opening_change=round(travel,5),
                pass_at_both=a["outcome"]==b["outcome"]=="pass",consistent=gate)


def chain(r):
    d=r["metrics"]
    acts=d["actions"]
    assert [a["item"] for a in acts]==["drawer","block","cup"]
    assert acts[0]["initial_sha256"]==d["initial_sha256"]
    assert acts[-1]["final_sha256"]==d["final_sha256"]
    assert math.isclose(acts[-1]["end_s"],d["duration_s"],abs_tol=1e-5)
    for a,b in zip(acts,acts[1:]):
        assert a["final_sha256"]==b["initial_sha256"] and a["end_s"]==b["begin_s"]
    assert r["interventions"]==r["retries"]==0
    for a in acts:
        out=dict(id=r["id"],item=a["item"],mode=r["mode"],rate_Hz=round(1/r["initial"]["dt"]),
                 raise_mm=round(1e3*r["initial"].get("tray_raise",0.)),sequence=r["outcome"],
                 events=" ".join(a["observed_events"]),global_flags=" ".join(r["events"]),
                 tip_mm=d["tip_mm"],slide_mm=d["wheel_slip_mm"],final_drawer_mm=d["open_end_mm"])
        keys="begin_s end_s prior_mm dock_mm acquired_ms carry_fraction rise_mm drift_mm open_result"
        keys+=" end_mm heading_deg retreat_mm initial_sha256 final_sha256"
        out.update({k:a[k] for k in keys.split()})
        yield out


def results(g):
    assert [len(g[k]) for k in INPUTS.split()]==[14,8,30,17,4,4,4]
    lo,hi,obs=chosen(g)
    selected={r["id"] for r in lo+hi+obs}
    rows=[scores(r,selected) for k in RIGID for r in g[k]]
    clock=[compare(a,b) for a,b in zip(lo,hi,strict=True)]
    sequences=[]
    for old,mid,new in zip(g["kitchen"],g["trayclear"],g["traytip"],strict=True):
        sequences.extend(chain(old))
        for trial,height in ((mid,.013),(new,.028)):
            assert trial["initial"]==dict(old["initial"],tray_raise=height)
            assert trial["assets_sha256"]==old["assets_sha256"]
            assert old["metrics"]["initial_sha256"]==trial["metrics"]["initial_sha256"]
            sequences.extend(chain(trial))
    return rows,clock,sequences

def plot(tables):
    from matplotlib.colors import ListedColormap
    from matplotlib.lines import Line2D
    style()
    good,bad,ink="#10796d","#b1472b","#162f43"
    rows=tables[0]
    ref=[r for r in rows if r["selected"] and r["mode"]=="M" and r["rate_Hz"]==4000]
    obs=[r for r in rows if r["selected"] and r["mode"]=="E"]
    ref.sort(key=lambda r:layout.FULL.index(r["task"]))
    assert len(ref)==len(obs)==len(layout.FULL)
    n=len(ref)
    fields=(*STAGES,"Machine")
    grid=np.array([[r[k] for k in fields] for r in obs])
    fig=plt.figure(figsize=(13.1,7.9),facecolor="white")
    axes=fig.subplots(1,3,gridspec_kw={"width_ratios":[1.35,.91,.84]})
    fig.subplots_adjust(top=.796,bottom=.125,left=.132,right=.973,wspace=.15)
    fig.text(.031,.935,"The same two arms across a household",fontsize=20,weight="bold",color=ink)
    count=sum(r["outcome"]=="pass" for r in obs)
    fig.text(.031,.885,f"{count} of {n} nominal actions pass with encoder feedback. One development case per action. No visual search.",fontsize=12)
    a,b,c=axes
    a.set_title("Which checks pass?",loc="left",pad=30)
    a.imshow(grid,vmin=0,vmax=1,cmap=ListedColormap(["#fbe3d9","#d9f1ed"]),aspect="auto",interpolation="nearest")
    for i in range(n):
        for j,v in enumerate(grid[i]):
            a.text(j,i,"✓" if v else "×",ha="center",va="center",fontsize=13,weight="bold",color=good if v else bad)
    a.set_yticks(range(n),[label(k) for k in layout.FULL],fontsize=10)
    a.set_xticks(range(len(fields)),["Dock","Grip","Move","Goal","Free","Robot"],fontsize=9)
    a.xaxis.tick_top()
    a.set_xticks(np.arange(len(fields)+1)-.5,minor=True)
    a.set_yticks(np.arange(n+1)-.5,minor=True)
    a.grid(which="minor",color="white",lw=2)
    a.tick_params(which="both",length=0)
    for s in a.spines.values():
        s.set_visible(False)
    b.set_title("Terminal error (mm)",loc="left",pad=30)
    for i,(r,e) in enumerate(zip(ref,obs,strict=True)):
        b.plot([r["end_mm"],e["end_mm"]],[i,i],lw=1.65,c="#8092a2")
        b.scatter(r["end_mm"],i,s=45,facecolors="white",edgecolors=ink,linewidths=1.3,zorder=3)
        b.scatter(e["end_mm"],i,s=20,color=good if e["outcome"]=="pass" else bad,zorder=4)
        text=e["first"].replace("_"," ") if e["first"] else "Passed"
        c.text(.015,i,text,va="center",fontsize=10,color=bad if e["first"] else good,weight="bold")
        if e["first"]:
            c.text(.97,i,f'{e["at_s"]:.2f} s',va="center",fontsize=10,ha="right",color=ink)
    b.set_xscale("log")
    b.set_xlim(.29,400.)
    b.set_xticks([.5,1,5,25,100,300],["0.5","1","5","25","100","300"])
    b.grid(axis="x",alpha=.23)
    b.axvline(25,color=bad,lw=1.05,ls="--")
    b.set_xlabel("3D error to command, log scale",fontsize=9)
    b.legend(handles=[Line2D([],[],ls="",marker="o",mec=ink,mfc="none",label="Reference"),
                      Line2D([],[],ls="",marker="o",color=good,label="Encoders",ms=4)],
             ncol=2,loc="lower left",bbox_to_anchor=(-.04,1.),frameon=False,fontsize=8,handletextpad=.2)
    c.set_title("First recorded flag",loc="left",pad=30)
    c.set_xlim(0.,1.)
    c.axis("off")
    for ax in (b,c):
        ax.set_ylim(n-.5,-.5)
        ax.set_yticks([])
        for i in range(0,n,2):
            ax.axhspan(i-.5,i+.5,color="#f4f7fa",zorder=0)
    fig.text(.031,.034,"The goal includes orientation, support, opening or work under load as applicable. The 25 mm line applies to free articles. Robot includes contacts, stability and drives.",fontsize=9)
    save(fig,"home")

def passed(rows):
    return sum(r["outcome"]=="pass" for r in rows)


def report(g,tables):
    rows,clock,sequences=tables
    ref,fine,obs=chosen(g)
    ok=[r for r in clock if r["consistent"] and r["pass_at_both"]]
    assert len(ok)==11 and passed(obs)==11
    assert [r["task"] for r in clock if not r["consistent"]]==["plate"]
    lines=["# G1 · one machine in a kitchen","",
        f"**{passed(obs)} of 15** nominal rigid actions pass with encoder control. "
        f"{len(ok)} pass both exact-state step sizes. The same four tasks fail in both modes. "
        "All starts are development scenes. These figures count distinct tasks. "
        "They cannot predict reliability in a new home.","",
        "![Stages and endpoint error](figures/home.svg)","",
        "The common Twin carries two 365 mm links per side, independent lifts, geared wrists, "
        "155 mm hand reach and a 64 mm distal strip with a 104 mm heel. The base rolls in under its own drive. "
        "The second arm, cases, transmissions and slide compliance remain in the model even during one-arm work. "
        "No fixtures, welds to objects, externally positioned hands, interventions or scene resets. "
        "The initial poses and dimensions are known and the obstacles are static. The cabinet has a handle, "
        "and the tools start upright or flat as shown. No autonomous search or wet operation is implied.","",
        "M uses privileged state. E follows the same target frames using quantized encoders, "
        "odometry scale error, packet loss, delay and modeled gravity compensation. "
        "The matched 4 kHz models have identical hashes. Repeating the same reference at "
        "8 kHz checks numerical sensitivity. The three runs for a task are correlated. "
        "Their counts must stay separate.","",
        "## Rigid actions","",
        "| Task | M 4 kHz | M 8 kHz | E 4 kHz | E drift mm | E terminal mm | E minimum support mm | E first contact issue |",
        "|---|---|---|---|---:|---:|---:|---|"]
    for a,b,r in zip(ref,fine,obs,strict=True):
        m=r["metrics"]
        issue=" / ".join(m["interference"] or []) or ("load" if "work" in r["events"] else "—")
        values=[label(r["initial"]["task"]),a["outcome"],b["outcome"],r["outcome"],
                f'{m["drift_mm"]:.2f}',f'{m["end_mm"]:.2f}',f'{m["tip_mm"]:.2f}',issue]
        lines.append("| "+" | ".join(values)+" |")
    brush=obs[-1]["metrics"]
    sponge=obs[6]["metrics"]
    plate=clock[3]
    lines.extend(["",
        "Drift is movement of the hand center in the object frame throughout the commanded carry. "
        "After drop it measures separation. Terminal error is the 3D distance from each target. "
        "Furniture is scored on retained travel. A pass also requires load and release criteria "
        "in the [frozen protocol](../paper/experiments.md). A flagged contact may occur after grip is lost. "
        "Gate times are detection times, not necessarily the initial cause.","",
        "### What changed","",
        f"- First nominal reference series passed {passed(g['homepilot'])}/14. Parking the idle arm "
        "closer to the mast and lowering the shelf grasp cleared the cabinet and upper shelf. "
        "The shelf passed on the same jar. The cupboard withdrawal uses 72 mm of chassis retreat to stay within geared yaw travel.",
        "- A lower wrist housing struck the donor during carton exchange. A larger vertical separation "
        "alone still gave a collision on withdrawal. Keeping the empty hand high and moving it aside "
        "before receiver transfer passed both rates and E. The two-hand bin retained opposing contact during transfer.",
        f"- The retail-envelope palm brush traveled {brush['stroke_mm']:.1f} mm under 2–18 N in E "
        f"and returned within {brush['end_mm']:.1f} mm. The rectangular sponge proxy covered "
        f"{sponge['stroke_mm']:.1f} mm in range. The brush adds normal compliance and a taller handle. "
        "The comparison does not isolate one feature. See [implement dimensions and assumptions](../paper/experiments.md). "
        "These are force and movement tests. No dirt removal was measured.",
        "- The two-hand bowl starts out clear in the revised trial but its guide and opposing carrier "
        "meet during closing. The spoon never lifts on either the stem or scoop. On the plate, holding the "
        "rim spacing through rotation removes the commanded squeeze but does not prevent loss and wheel unloading. "
        "Do not redesign just for the last numeric result. Test thin pickup and a complementary under-edge support "
        "on a passive jig before selecting a hand.",
        f"- All 15 rate pairs keep the same flags. The plate misses the drift-change tolerance "
        f"({plate['drift_change_mm']:.2f} mm). The {len(ok)} passes differ by at most "
        f"{max(r['position_change_mm'] for r in ok):.3f} mm at placement and "
        f"{max(r['drift_change_mm'] for r in ok):.3f} mm in drift. Yaw comparison uses magnitudes "
        "of heading errors. These are timestep checks on one solver and contact law.","",
        "## One continuous drawer, block and cup sequence","",
        "Arm A opens the drawer and retreats. Arm B reaches inside and brings the block to the worktop. "
        "A reorients the cup. The position of the loose block follows the actual pull. "
        "The controller anticipates 156 mm travel and receives no correction from the scorer. "
        "Initial scene hashes match across grasp heights. Joint positions, velocities, activation and time "
        "match exactly across each action boundary. The controller queues and contact state live in one process.","",
        "| Grasp height mm | Mode | kHz | Drawer mm | Block drift mm | Block end mm | Cup end mm | Wheel slip mm | Min support mm | Overall |",
        "|---:|---|---:|---:|---:|---:|---:|---:|---:|---|"])
    for k in ("kitchen","trayclear","traytip"):
        for r in g[k]:
            c,d=r["initial"],r["metrics"]
            _,u,v=d["actions"]
            lines.append(f'| {35+round(1000*c.get("tray_raise",0.))} | {r["mode"]} | '
                         f'{round(.001/c["dt"])} | {d["open_end_mm"]:.2f} | {u["drift_mm"]:.2f} | '
                         f'{u["end_mm"]:.2f} | {v["end_mm"]:.2f} | {d["wheel_slip_mm"]:.2f} | '
                         f'{d["tip_mm"]:.2f} | {r["outcome"]} |')
    z=g["traytip"]
    lines.extend(["",
        f"**{passed(z)}/4** at 63 mm in one room. At 35 and 48 mm the assembled guide strikes "
        "the 90 mm rail. The second change uses the actual underside at 33.6 mm above the grip "
        "center. It leaves 6.6 mm clearance at the commanded pose and 18 mm overlap on the block. "
        "The rail height and block position are unchanged. Check new rail heights, block poses and sizes "
        "before generalizing. The prescribed motion continues after contact to expose failure propagation. "
        "It is unsuitable for powered use.","",
        "## Reproduction","",
        "Use [initial conditions and event records](home.csv), [paired clocks](homeclock.csv) "
        "and [continuous stages](homechain.csv). Source IDs and exact replay commands are in the run shards. "
        "From the repository root with the pinned CPU environment active, run the following.","",
        "```sh",f"python -m robot.run replay {z[2]['id']}", "python -m scripts.home_report",
        "python -m unittest discover -s tests -p test_home.py","```","",
        *sources(g),"","The numerical flag column uses the generic cloth-report filter. "
        "Use the paired clocks table for the complete rigid convergence check.",""])
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(20000000):
        g=groups(INPUTS)
        tables=results(g)
        for k,rows in zip(TABLES,tables,strict=True):
            write_table(E/(k+".csv"),rows)
        plot(tables)
        (E/"home.md").write_text(report(g,tables))
