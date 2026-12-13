"""F38i. Reconcile a wrist vector with motion directly at the wet plate."""
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,E,write_table,style,save,plt,COLORS,sources
from scripts.drive_sample import reading
from scripts.rim_drift import trials,LABELS,PICKS

INPUTS="driverack rimdrift"


def inspect(r):
    m=r["metrics"]
    z=m["creep"]
    tr=np.asarray(z["trace"])
    assert tr.shape[1]==11 and np.allclose(np.diff(tr[:,0]),.1)
    assert np.all(np.diff(tr[:,[6,8,9]],axis=0)>=0.)
    assert (tr[:,8]<=tr[:,9]+1.e-6).all() and z["saturated_Ns"]<=z["total_Ns"]
    assert z["absent"]==0 and z["samples"]>3000
    assert z["start_s"]<=z["peak_s"]<=z["end_s"]
    d=z["world_z_mm"]+z["projected_z_mm"]
    assert abs(d)<=z["peak_mm"]+1.e-5 and abs(z["peak_mm"]-m["slip_mm"])<=1.e-6
    dx,dy,dz=z["contact_mm"]
    assert np.linalg.norm(z["contact_mm"])<=z["travel_mm"]+1.e-5
    assert np.all(np.linalg.norm(tr[:,3:6],axis=1)<=tr[:,6]+2.e-6)
    assert np.max(abs(tr[:,1]+tr[:,2]))<=m["slip_mm"]+1.e-5
    return dict(peak_s=z["peak_s"],grasp_sha256=z["initial"],start_s=z["start_s"],end_s=z["end_s"],
                absent=z["absent"],samples=z["samples"],ratio=z["ratio"],height_mm=d,world_mm=z["world_z_mm"],
                tilt_part_mm=z["projected_z_mm"],tangent_x_mm=dx,tangent_y_mm=dy,tangent_z_mm=dz,
                abs_path_mm=z["travel_mm"],mean_normal_N=z["total_Ns"]/(z["peak_s"]-z["start_s"]),
                limit_share=z["saturated_Ns"]/z["total_Ns"],sampled_min_span_mm=min(z["span_mm"],tr[:,10].min()),
                peak_span_mm=z["span_mm"],last_abs_mm=tr[-1,6],last_z_mm=tr[-1,5])


def results(g):
    base={r["initial"]["matched_case"]:r for r in g["driverack"]}
    rows=[]
    for i,(r,c) in enumerate(zip(g["rimdrift"],trials(),strict=True)):
        case=c["matched_case"]
        old=base[case]
        m=dict(r["metrics"])
        d=m.pop("creep")
        selected=i//len(PICKS)
        assert r["initial"]==c and d["ratio"]==c["carry_ratio"]
        if selected!=1:
            assert r["assets_sha256"]==old["assets_sha256"]
        if selected==0:
            assert m==old["metrics"] and r["events"]==old["events"]
        if selected in (2,3):
            assert d["initial"]==rows[i%len(PICKS)]["grasp_sha256"]
        info=reading(r)
        hit=r["outcome"]=="pass" and info["slip_mm"]<=8. and info["lower_mm"]>=2.
        rows.append(dict(**info,**inspect(r),change=LABELS[selected],target=hit,
                         original=old["id"],case=case,offset_mm=c["lip"]*1000,
                         delta_mm=m["slip_mm"]-old["metrics"]["slip_mm"]))
    assert len(rows)==45
    return rows


def plot(g):
    rows=results(g)
    fig,axes=plt.subplots(2,2,figsize=(11.7,8.25))
    fig.subplots_adjust(left=.083,right=.974,bottom=.121,top=.812,hspace=.53,wspace=.28)
    fig.suptitle("The wet plate moves against the pads",x=.04,y=.965,ha="left",weight="bold",fontsize=18)
    fig.text(.04,.885,"Assisted unload   /   220 mm disc   /   5 ms observations   /   28 mm grip offset unless marked   /   original command timing",fontsize=10.1)
    for j,idx in enumerate((8,11)):
        d=g["rimdrift"][idx]["metrics"]["creep"]
        x=np.array(d["trace"])
        t=x[:,0]-d["start_s"]
        a=axes[0,j]
        for yi,name,color,ls in zip((x[:,1]+x[:,2],x[:,5],x[:,6],x[:,2]),
                ("Wrist Z","Contact Z","Contact path","Projection"),("#185d63","#bf5e2f","#8194ae","#87608c"),
                ("-","--","-","-")):
            a.plot(t,yi,label=name,c=color,ls=ls,lw=1.7)
        a.axvline(d["peak_s"]-d["start_s"],ls=":",c="#385567",lw=1.)
        a.set(ylim=(-.6,20.),xlabel="Time after grasp (s)",ylabel="Displacement (mm)")
        a.set_title(("A    A mode at 4 kHz","B    M mode at 8 kHz")[j],loc="left")
        a.legend(loc="upper left",ncols=2,frameon=False,fontsize=8.4)
    a=axes[1,0]
    a.axhline(10.,c="#9e3534",ls="--",lw=1.)
    a.axhline(8.,c="#677883",ls=":",lw=1.)
    for i,k in enumerate((135,139,143)):
        t=[r for r in rows if r["case"]==k]
        a.plot(np.arange(5)+.06*(i-1),[r["slip_mm"] for r in t],color=COLORS[i],lw=1.25,
               marker="o^s"[i],ms=5,label=t[0]["mode"])
    a.set_xticks(range(5),["Original","8 kHz","Ratio 4","Ratio 16","26 mm"],rotation=15)
    a.set_title("C    Stepped face with M6 drive",loc="left")
    a.set(ylim=(0.,11.8),ylabel="Peak drift (mm)")
    a.legend(loc="lower right",ncols=3,fontsize=8.4,frameon=False)
    a=axes[1,1]
    for i,(label,motor,face) in enumerate((("M6 full","M6","Full"),("M1 stepped","M1","Step"),("M6 stepped","M6","Step"))):
        r=[p for p in rows if p["motor"]==motor and p["face"]==face]
        assert len(r)==15
        a.scatter([p["peak_span_mm"] for p in r],[p["slip_mm"] for p in r],label=label,marker="os^"[i],
                  color=COLORS[i],s=29,alpha=.85)
    a.axhline(10.,c="#9e3534",ls="--",lw=1.)
    a.set_title("D    Contact span at peak drift",loc="left")
    a.set(xlabel="Shorter support span (mm)",ylabel="Peak drift (mm)",ylim=(0.,11.8))
    a.legend(loc="upper right",bbox_to_anchor=(1.,.81),fontsize=8.4,frameon=False)
    fig.text(.04,.026,"Top panels show the two failed cycles. The vertical marker indicates maximum drift. Total path keeps growing after the plate seats.",fontsize=9.1)
    save(fig,"creep")

def report(g):
    rows=results(g)
    assert sum(r["passed"] for r in rows)==43
    assert [i for i,r in enumerate(rows) if not r["passed"]]==[8,11]
    worst=max(abs(r["height_mm"]-r["tangent_z_mm"]) for r in rows)
    lines=["# Where the disc moves","",
           "![Contact displacement and grip span](figures/creep.svg)","",
           "## F38i · twenty-two centimetre assisted unload","",
           "The stepped M6 combination loses a different grip when",
           "the step is halved. Case 143, synthetic camera mode A,",
           "slips 10.037 mm at 4 kHz but only 1.806 mm at 8 kHz.",
           "On the same start, known-state case 135 changes from",
           "2.667 to 10.978 mm. Both failures reach placement.",
           "A final position alone would conceal substantial motion",
           "between pad and disc. These are original F38e commands",
           "before the wire schedule. Compare the [separate timing",
           "study](serial.md) on the complete development matrix.","",
           "| Test | Pass | Also ≤8 mm | Worst full M6 | Worst stepped M1 | Worst stepped M6 | Min clearance |",
           "|---|---:|---:|---:|---:|---:|---:|"]
    for label in LABELS:
        t=[r for r in rows if r["change"]==label]
        worsts=[max(r["slip_mm"] for r in t if r["motor"]==k and r["face"]==p)
                for k,p in (("M6","Full"),("M1","Step"),("M6","Step"))]
        dims=" | ".join(f"{v:.3f}" for v in worsts)
        lines.append(f"| {label} | {sum(r['passed'] for r in t)}/9 | {sum(r['target'] for r in t)}/9 | "
                     f"{dims} | {min(r['lower_mm'] for r in t):.3f} |")
    lines+=["","All distances in millimetres. Only one setting changes per",
            "row. Default ratio 8, offset 28 mm and 4 kHz. The control",
            "repeats exactly match all nine assets, events and earlier",
            "metrics. At the carry onset, position, speed and command",
            "digests match across all three impedance settings. Changing",
            "impedance during carry changes all contacts. Use these",
            "rows as a numerical sensitivity test. Lowering the wrist",
            "by 2 mm costs clearance and misses the 8 mm target twice.",
            "Retain 28 mm for now.","",
            "## At the two failed grips","",
            "| Case | Time (s) | World Z | Orientation | Tangential Z | Absolute path | Span | Near limit |",
            "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for j in (8,11):
        r=rows[j]
        v=" | ".join(f"{r[k]:.3f}" for k in ("peak_s","world_mm","tilt_part_mm","tangent_z_mm","abs_path_mm","peak_span_mm"))
        lines.append(f"| {r['case']} | {v} | {100*r['limit_share']:.1f}% |")
    lines+=["","All displacements refer to the original peak of the",
            "relative wrist vector, in mm. World Z measures the change",
            "in vertical wrist-to-disc separation. Orientation is the",
            "remaining projection onto the disc's local vertical axis.",
            "Tangential Z integrates relative pad motion at the contacts,",
            "weighted by normal force after dropping the normal velocity.",
            "It is an independent comparison to the sum of world and",
            f"orientation terms. The largest difference is {worst:.3f} mm",
            "over all 45 trials. Neither failed grip loses every",
            "contact. About half the normal impulse at the peak occurred",
            "at 99% or more of the modeled friction limit including",
            "torsion. Both pads together carried about 65 N on average.",
            "The absolute path integrates speed without cancellation.",
            "Span is the shorter of the two contact spans along the",
            "disc's vertical axis. The minimum span column in the",
            "[table](creep.csv) uses the retained 100 ms samples and",
            "the peak, so it can miss a shorter instant between them.","",
            "## What to change","",
            "All fifteen full-width M6 results stay below 1.38 mm on",
            "this one assisted motion. Test a larger bearing surface",
            "while keeping the narrow rolled edge for cloth. Compare",
            "both dish sizes, arm clearances, hand mass and acquisition.",
            "The relation between span and slip can also run in reverse",
            "as the plate moves. Measure the span at initial grasp.",
            "Reserve conclusions about real wet friction for a restrained",
            "force and slip test on unbreakable pieces.","",
            "Run `python -m scripts.rim_drift`, then the rimdrift",
            "batch and `python -m scripts.creep_report`. See the",
            "[protocol](../paper/experiments.md) for the contact",
            "formulation. Rerun IDs in the table. Each record has",
            "a signed time series through the last pre-release sample.",""]
    return "\n".join(lines+sources(g))+"\n"


if __name__=="__main__":
    with Budget().reserve(10_000_000):
        style()
        g=groups(INPUTS)
        write_table(E/"creep.csv",results(g))
        plot(g)
        (E/"creep.md").write_text(report(g))
