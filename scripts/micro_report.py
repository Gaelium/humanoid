"""G3a. Compare clocks at fixed mesh separately from spatial refinement."""
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import E,groups,sources,style,save,plt,write_table,device_report,perf

INPUTS="micropick"
PAIRS=((0,1,"Edge 4 → 2 mm"),(2,3,"Center 4 → 2 mm"),(1,5,"Edge 240 → 768 kHz"),
       (5,4,"Edge 2 → 1 mm"))


def results(g):
    batch,=g.values()
    assert len(batch)==6
    rows=[]
    for r in batch:
        c,m=r["initial"],r["metrics"]
        grid=m["local_grid"]
        a=m["at_lift"]
        assert abs(grid["area_m2"]-.0432)<1.e-8
        assert r["outcome"]=="pass" and not r["events"]
        assert not r["interventions"]
        rows.append(dict(run=r["id"],layers=c["layers"],mm=c["focus_mm"],
                         kHz=int(round(.001/c["dt"])),vertices=grid["n_per_layer"],faces=grid["faces_per_layer"],
                         mass_g=m["mass_g"],held_mm=m["hold_min_mm"],raised_pct=100*m["mass_fraction"],
                         drift_mm=m["slide_mm"],peak_N=m["peak_jaw_N"],ridge_mm=a["ridge_mm"],
                         gap_mm=a["gap_mm"],loaded=a["both_fraction"],
                         before_left_N=a["mean_contact_N"][0],before_right_N=a["mean_contact_N"][1],
                         peak_pressure_kPa=m["pressure_kPa"],hinge_rad=m["hinge_rad"],strain=m["strain"],
                         sheet_indent_mm=m["plane_indent_mm"],jaw_indent_mm=m["jaw_indent_mm"],
                         vf_indent_mm=m["vf_indent_mm"],ee_indent_mm=m["ee_indent_mm"],
                         release_mm=m["release_mm"],lower_lift_mm=m["lower_mm"][0],
                         lower_move_mm=m["lower_mm"][1],lower_contact=m["lower_contact"],**perf(r)))
    for i,j,_ in PAIRS:
        a,b=[batch[h]["initial"].copy() for h in (i,j)]
        changed={k for k in set(a)|set(b) if a.get(k)!=b.get(k)}
        assert changed==({"dt"} if (i,j)==(1,5) else {"focus_mm"})
        if changed=={"dt"}:
            assert batch[i]["metrics"]["local_grid"]==batch[j]["metrics"]["local_grid"]
    return rows


def changes(rows):
    for i,j,name in PAIRS:
        a,b=rows[i],rows[j]
        diff=[b[k]-a[k] for k in ("held_mm","raised_pct","drift_mm","ridge_mm")]
        yield name,*diff,100*(b["peak_N"]/a["peak_N"]-1),all(abs(x)<=5. for x in diff[:3])


def panel(rows):
    style()
    f,(a,b)=plt.subplots(1,2,figsize=(11.7,5.35),gridspec_kw=dict(width_ratios=(1.,1.1)))
    f.subplots_adjust(top=.75,bottom=.21,wspace=.21,left=.169,right=.957)
    f.text(.04,.9,"How sensitive is cloth pickup to the mesh?",size=18,weight="bold")
    f.text(.04,.833,"Guided R8 pinch   /   240 × 180 mm free material   /   The 2 mm repeat separates space from time",size=11)
    y=np.arange(4)
    delta=list(changes(rows))
    a.set_title("Absolute change in outcome",loc="left",pad=12)
    a.set_yticks(y,[x[0] for x in delta])
    a.set_xlim(0.,5.25)
    a.axvline(5.,ls="--",color="#9c4828")
    colors=["#11766d","#464e8e","#ae7322"]
    for k,label in enumerate(("Lift, mm","Area, pp","Drift, mm")):
        v=np.abs([d[k+1] for d in delta])
        a.scatter(v,y+(k-1)*.185,s=47,label=label,color=colors[k],zorder=3)
    a.set_ylim(3.49,-.45)
    a.legend(loc="lower right",bbox_to_anchor=(.9,0.),ncol=1,frameon=False)
    a.set_xlabel("mm or percentage points · acceptance ≤5")
    b.set_title("Change in peak jaw load",loc="left",pad=12)
    v=np.array([row[-2] for row in delta])
    b.barh(y,v,height=.45,color=["#ae4a26" if abs(x)>10 else "#11766d" for x in v])
    for i,x in enumerate(v):
        b.text(x+(1 if x>=0 else -1)*.63,i,f"{x:+.2f}%",ha="left" if x>=0 else "right",va="center",size=10)
    b.axvline(0.,color="#2d434e",lw=1.)
    b.set_yticks(y,[""]*len(y))
    b.set_xlim(-20,23)
    b.set_ylim(3.49,-.45)
    b.set_xlabel("Percent relative to first condition")
    f.text(.04,.045,"One run per setting. The 10% color cue for force is descriptive. The original agreement rule covers motion only.",size=10)
    save(f,"micro")


def report(g,rows):
    batch=g[INPUTS]
    out=["# G3a · Refinement at the hand","",
         "The six guided attempts passed the acquisition, hold and release checks. The three motion measures "
         "met the registered local agreement rule in each pair. Peak jaw force changed by more than "
         "10% in both edge mesh comparisons. Do not size the drive or choose an end radius from this result.",
         "","![Paired changes](figures/micro.svg)","",
         "These are two distinct idealized starts. A single strip of material at the edge and two "
         "initially aligned layers at the center share a 4 mm background, fixed table and the same "
         "finite gripper model. The hand has prescribed guides with compliant, driven contact. The "
         "mobile robot, clutter, tubular clothing and actual textiles remain separate tests.",
         "","[All metrics and device samples summarized by run](micro.csv). Vertex and face counts are per layer. "
         "Area is the raised mass fraction for uniform areal density. Held height is the lowest maximum "
         "height during the scored hold. 1 mm is a local material spacing, not a full uniform grid.",
         "","| Run | Layers | mm | kHz | Vertices | Faces | Lift, mm | Raised, % | Drift, mm | Jaw peak, N | Steps/s | Wall, s |",
         "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for i in (0,1,5,4,2,3):
        x=rows[i]
        out.append("| {run} | {layers} | {mm} | {kHz} | {vertices} | {faces} | {held_mm:.3f} | "
                   "{raised_pct:.2f} | {drift_mm:.3f} | {peak_N:.3f} | {steps_s:,.0f} | {wall_s:.2f} |".format(**x))
    out.extend(["","## Matched changes","",
                "Each line changes one parameter. Report signed differences, second minus first. "
                "Require matching decisions and no more than 5 mm in held height or patch drift "
                "and 5 percentage points of raised area. Inspect ridge height just before lift. "
                "The load percentages use the first condition as the denominator.",
                "","| Pair | Lift, mm | Raised, pp | Drift, mm | Ridge, mm | Peak force, % | Motion rule |",
                "|---|---:|---:|---:|---:|---:|---|"])
    for name,h,v,d,z,f,ok in changes(rows):
        out.append(f"| {name} | {h:+.4f} | {v:+.3f} | {d:+.4f} | {z:+.4f} | {f:+.3f} | {'met' if ok else 'missed'} |")
    out.extend(["","The 2 mm edge clock pair uses exactly the same rest mesh. Matching the finer "
                "clock, the edge comparison reached 74.979 vs 74.925 mm with 6.029 vs 6.319 mm "
                "of drift (1 and 2 mm). Contact load on each side and the pre-lift ridge already "
                "differ before the transport. At the center the lower sheet rose 1.456 vs 0.608 mm "
                "at 4 and 2 mm. Neither case recorded lower contact during hold. This gives two "
                "scales at the center. Wrinkle spectrum, fold shape, point stresses and multilayer "
                "acquisition from a real pile remain unvalidated.",
                "","Use the [material comparison](cotton.md), [earlier convergence failures](mesh.md) "
                "and [unpowered comparison](../hardware/surface.md) when interpreting this result. "
                "The 1,800 N/m stretching and 40 µN m bending terms are isotropic assumptions. "
                "This is static refinement with shared vertices. It does not adapt during a fold.",
                "",*device_report(batch),"",
                "Timing includes any pacing and other work on the laptop. Repeated starts after host "
                "interruptions retained the earlier rows. Reproduce the report with `python -m scripts.micro_report`. "
                f"The 1 mm replay is `bash scripts/gpu-run.sh replay {rows[4]['run']}`.",
                "",*sources(g)])
    return "\n".join(out)+"\n"


if __name__=="__main__":
    with Budget().reserve(22_000_000):
        g=groups(INPUTS)
        rows=results(g)
        out=report(g,rows)
        write_table(E/"micro.csv",rows)
        panel(rows)
        (E/"micro.md").write_text(out)
