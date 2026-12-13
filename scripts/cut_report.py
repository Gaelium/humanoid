"""F43c. Preserve the failed edge attempts and distinguish grip from release."""
import numpy as np

from robot.ledger import canonical
from robot.storage import Budget
from scripts import cut_checks,stitch_report
from scripts.cloth_report import E,groups,sources,save,style,plt,COLORS,NUMERICAL,perf,device_report,write_table

INPUTS="garmentlift garmentslow"
TABLES=("cutlift","cutsides")
SPEED={"jaw_speed","slider_speed","shaft_speed"}
INVALID=NUMERICAL|{"raster","patch_observer"}


def observe(r):
    c,m,e=r["initial"],r["metrics"],set(r["events"])
    assert (r["outcome"]=="pass")== (not e)
    assert m["reference"]["feasible"]
    assert len(m["state_sha256"])==len(m["endpoint_sha256"])==64
    assert m["trace_samples"]==round(100*m["duration_s"]) and len(m["jaw_drive"])==2
    sewn=c["sewn"]
    use=slice(None) if sewn else slice(1,2)
    assert ("ties" in m)==sewn
    assert ("seam_gap" in e)==(m.get("extension_mm",0.)>1.5)
    assert ("lost_fold" in e)==(min(m["carry_fraction"])<.9 or max(m["longest_gap_ms"])>=60.)
    assert ("dwell" in e)==(min(m["hold_fraction"])<.90)
    assert ("second" in e)==(not sewn and (m["lower_mm"][0]>=8. or m["lower_mm"][1]>=10.))
    assert ("lower_bite" in e)==(not sewn and m["under_dwell_N"]>=.05)
    assert ("retained" in e)==(m["end_all_N"]>.001)
    assert ("release" in e)==(m["retreat_mm"]<80.)
    assert bool(sum(x["faces"] for x in m["crossings"]))==("face_into_hand" in e)
    assert ("slide" in e)==(min(m["patch_size"])==0 or max(m["tracking_mm"])>12.)
    assert ("lift" in e)==(np.min(m["crest_mm"][use])<40. or min(m["raised"][use])<.05)
    pickup=not (e&{"dwell","lift"})
    separation=pickup and not (e&{"lower_bite","second"}) if not sewn else None
    sides=[]
    header=dict(id=r["id"],case=r["case"],item=c["item"],sewn=sewn,press_mm=c["press_mm"],
                inset_mm=round(1000*c["inset"]),pitch_mm=c["pitch"],order=c["order"],
                hz=round(1./c["dt"]),phase=c["diagonal"],k_N_m2=c["seam_k"] if sewn else None)
    for j,hand in enumerate("ab"):
        d=m["jaw_drive"][j]
        count=m["patch_size"][j]
        sides.append(dict(**header,hand=hand,hold=m["hold_fraction"][j],carry=m["carry_fraction"][j],
                          interruption_ms=m["longest_gap_ms"][j],points=count,
                          bottom_points=m["patch_under"][j],shift_mm=m["tracking_mm"][j] if count else None,
                          carry_shift_mm=m["carry_motion_mm"][j] if count else None,
                          lower_crest_mm=m["crest_mm"][0][j],upper_crest_mm=m["crest_mm"][1][j],
                          lower_hem_mm=m["hem10_mm"][0][j],upper_hem_mm=m["hem10_mm"][1][j],
                          low_clear=m["hem_fraction"][0][j],top_clear=m["hem_fraction"][1][j],
                          load_N=d["peak_N"],shaft_mm_s=d["speed_mm_s"],slide_mm_s=d["slider_mm_s"],
                          pair_mm_s=m["peak_pair_mm_s"][j],peak_ms=m["jaw_peak_ms"][j],
                          excess_ms=m["excess_ms"][j]))
    def high(k):
        return max(d[k] for d in sides)
    count=min(m["patch_size"])
    row=dict(**header,acquisition=pickup,separation=separation,tracking="slide" not in e,
             carry="lost_fold" not in e,clear=not e&{"retained","release","settle"},
             speed=not bool(e&SPEED),numerical=bool(e&INVALID),pass_all=not e,events=" ".join(r["events"]),
             crest_mm=np.min(m["crest_mm"][use]),raised=min(m["raised"][use]),
             hem_mm=np.min(m["hem10_mm"][use]),hem_fraction=np.min(m["hem_fraction"][use]),
             full_mm=m["whole_gap_mm"],patch_min=count,shift_mm=max(m["tracking_mm"]) if count else None,
             hold=min(m["hold_fraction"]),transport=min(m["carry_fraction"]),first_s=m["first_all_s"],
             under_N=m["under_dwell_N"],lower_z_mm=m["lower_mm"][0],lower_xy_mm=m["lower_mm"][1],
             end_N=m["end_all_N"],retreat_mm=m["retreat_mm"],end_speed=m["end_speed95_m_s"],
             area_ratio=m["projection"],raster=m["raster"],seam_mm=m.get("extension_mm"),
             tie_N=m.get("link_N"),pressure_kPa=m["pressure_kPa"],down_N=m["peak_down_N"],
             jaw_N=m["peak_jaw_N"],shaft_mm_s=high("shaft_mm_s"),slide_mm_s=high("slide_mm_s"),
             pair_mm_s=high("pair_mm_s"),excess_ms=high("excess_ms"),**perf(r))
    return row,sides


def results(g):
    old,new=g["garmentlift"],g["garmentslow"]
    assert [r["initial"] for r in new]==cut_checks.slow()
    rows,sides=[],[]
    for a,b in zip(old,new,strict=True):
        assert b["initial"]==dict(a["initial"],travel=2.)
        assert b["assets_sha256"]==a["assets_sha256"]
        assert a["events"]==["reference"]
        assert b["metrics"]["reference"]==stitch_report.motion(canonical(dict(b["initial"],sewn=True)))
        result,readings=observe(b)
        rows.append(dict(original=a["id"],**result))
        sides+=readings
    return rows,sides


def plot(g,tables):
    style()
    rows,_=tables
    fig,axes=plt.subplots(2,2,figsize=(12.2,7.8))
    fig.subplots_adjust(left=.075,right=.97,bottom=.10,top=.83,wspace=.26,hspace=.49)
    fig.suptitle("Lifting two layers on a plain table",x=.04,y=.99,ha="left",fontsize=18,weight="bold")
    fig.text(.04,.925,"Guided two-hand simulation  /  64 mm stepped ends  /  10 mm mesh  /  48 kHz  /  16 attempts",fontsize=11)
    a,b,c,d=axes.ravel()
    for ax in (a,b,c,d):
        ax.grid(axis="y",alpha=.2)
    labels=("Tee, sewn","Tee, loose","Pants, sewn","Pants, loose")
    for i,lab in enumerate(labels):
        q=np.array(g["garmentslow"][8+i]["metrics"]["trace"])
        count=4 if i%2==0 else 2
        a.plot(q[:,0],q[:,7-count:7].min(axis=1),lw=1.55,ls="--" if i%2 else "-",
               c=COLORS[i],label=lab)
    a.axvspan(3.05,3.35,alpha=.15,color="#576878")
    a.axhline(40.,lw=.9,ls=":",color="#526878")
    a.set(xlabel="Time (s)",ylabel="Minimum target crest (mm)",xlim=(0,9.4))
    fig.legend(*a.get_legend_handles_labels(),loc="upper left",bbox_to_anchor=(.036,.91),ncol=4,
               frameon=False,fontsize=9)
    for ax,title in zip((a,b,c,d),("A   Hold and return at 48 mm inset, 6 mm approach",
                          "B   Deep grip trades speed for tracking",
                          "C   Raised mass through the dwell",
                          "D   Independent checks across all starts"),strict=True):
        ax.set_title(title,loc="left",fontsize=11,pad=10)
    for j,marker in enumerate(("o","^")):
        for i,q in enumerate(rows[8+4*j:12+4*j]):
            b.scatter(q["shift_mm"],q["slide_mm_s"],marker=marker,s=62,c=COLORS[i],zorder=3,
                      label=("6 mm","3 mm")[j] if i==0 else None)
    b.set(xlabel="Worst tracked motion through lift (mm)",ylabel="Peak slide speed (mm/s)",xlim=(0,82),ylim=(15,65))
    b.fill_between([0,12],[15,15],[40,40],color="#c1e7dc",alpha=.4,zorder=0)
    b.axhline(40.,ls="--",lw=1.,color="#637789")
    b.axvline(12.,ls="--",lw=1.,color="#637789")
    from matplotlib.lines import Line2D
    b.legend(handles=[Line2D([],[],marker=k,color="#364a59",ls="none",label=n)
                      for k,n in (("o","6 mm"),("^","3 mm"))],frameon=False,ncol=2,fontsize=9,loc="upper right")
    for i in range(4):
        for j in range(4):
            q=rows[4*j+i]
            x=j+.18*(i-1.5)
            if q["raised"]==0.:
                c.scatter(x,0,marker="x",s=24,c=COLORS[i])
            else:
                c.bar(x,100*q["raised"],width=.15,color=COLORS[i])
    c.axhline(5.,ls="--",lw=1.,color="#637789")
    c.set(xticks=range(4),xticklabels=["1 / 6","1 / 3","48 / 6","48 / 3"],ylim=(-2.,40.),
          xlabel="Inset / approach height (mm)",ylabel="Target mass above 25 mm (%)")
    names=["Lift","Carry","Track","Speed","Clear","All"]
    for i,k in enumerate(("acquisition","carry","tracking","speed","clear","pass_all")):
        n=sum(q[k] for q in rows)
        d.bar(i,n,color=COLORS[0 if i==5 else 4],width=.68)
        d.text(i,n+.75,str(n),ha="center",fontsize=10)
    d.set(xticks=range(6),xticklabels=names,yticks=range(0,19,3),ylabel="Attempts meeting check",ylim=(0.,19.))
    save(fig,"cutlift")

def report(g,tables):
    rows,sides=tables
    active=g["garmentslow"]
    n=sum(t["pass_all"] for t in rows)
    t=rows[10]
    assert (n,t["item"],t["sewn"],t["pass_all"])==(1,"pants",True,True)
    hold=[t for t in rows if t["acquisition"]]
    separated=[t for t in hold if t["separation"]]
    assert all(not t["acquisition"] for t in rows[:8])
    assert all(t["carry"] for t in hold)
    assert all(t["full_mm"]<=0 for t in hold)
    speeds=[r for r in sides if r["case"] in (9,11)]
    assert all(r["excess_ms"]>0. for r in speeds)
    text=["# Which layers came off the table?","",
          "F43c · A guided mechanical lift and return on a continuous surface.",
          "The load-bearing contact is simulated. There are no cloth pins,",
          "surface slots, lift constraints or state resets. Both cuts start",
          "flat and accurately aligned. The full arm dynamics, perception",
          "and unstructured piles are outside this comparison.","",
          f"**{n} of {len(rows)} passes all checks.** The sewn pants at 48 mm inset and",
          f"6 mm approach lift both ankle regions. At least {t['raised']:.1%} of each panel",
          f"is raised 25 mm or more during the hold. The lowest side's hem p10 is",
          f"{t['hem_mm']:.2f} mm above the initial surface. The article still touches",
          "the table. This is a local grasp, return and verified withdrawal.",
          "It cannot establish full pickup, placement on another surface or a fold.","",
          "![Two-hand grip and release measurements](figures/cutlift.svg)","",
          "For sewn items the target includes both panels. For separation",
          "only the top chart is targeted and the lower chart must stay down.",
          "The height curves use the lowest crest across targeted sides and",
          "panels. The shaded interval marks the 300 ms dwell. The shaded",
          "lower-left region in B meets both travel and slide speed limits.",
          "Crosses in C denote zero mass above threshold. A clear hand in D",
          "can follow a failed lift. These counts are independent conditions.","",
          "## What held and what failed","",
          "All eight approaches 1 mm from the free edge lose opposing contact",
          "before dwell. None lift. Two loose cases have no material patch at",
          "the measurement time. Their displacement entries are missing rather",
          "than zero. All 16 use the corrected 2 s return after the previous",
          "[1.4 s reference rejections](stitch.md). No earlier result is replaced.","",
          "| Case | Pattern | Layers | Height mm | Hold | Crest mm | Tracked mm | Slide mm/s | Seam Δ mm | Result |",
          "|---:|---|---|---:|---:|---:|---:|---:|---:|---|"]
    for q in rows[8:]:
        seam="—" if q["seam_mm"] is None else f"{q['seam_mm']:.3f}"
        kind="Sewn" if q["sewn"] else "Loose"
        text.append(f"| {q['case']} | {q['item']} | {kind} | {q['press_mm']} | {q['hold']:.0%} | "
                    f"{q['crest_mm']:.2f} | {q['shift_mm']:.2f} | {q['slide_mm_s']:.2f} | {seam} | "
                    f"{q['events'] or 'Pass'} |")
    text+=["","All rows above start 48 mm into the material. The approach is the",
           "commanded contact height with the spring preload treated separately.",
           "The actual jaw motion comes from the simulated drive and contact.","",
           f"- {len(hold)} starts acquire and retain at least 90% opposing contact",
           f"  during hold and return. {sum(r['tracking'] for r in hold)} of those also stay within 12 mm of",
           "  tracked motion. The metric includes deformation of the patch.",
           "- The sewn tee carries both sides, but exceeds the assumed 1.50 mm",
           f"  seam limit by {rows[8]['seam_mm']-1.5:.3f} mm. At 3 mm neither sewn cut lifts.",
           f"- {len(separated)} loose starts locally separate the upper chart. The lower chart",
           f"  rises at most {max(t['lower_z_mm'] for t in separated):.2f} mm and its center moves at most",
           f"  {max(t['lower_xy_mm'] for t in separated):.3f} mm horizontally. No lower tip channel",
           "  reaches 0.05 N during their dwell. None passes all checks.",
           f"- Both loose 6 mm cases exceed 40 mm/s for {min(r['excess_ms'] for r in speeds):.2f} to",
           f"  {max(r['excess_ms'] for r in speeds):.2f} ms per moving pair, peaking at",
           f"  {min(r['peak_ms'] for r in speeds):.1f}–{max(r['peak_ms'] for r in speeds):.1f} ms.",
           "  The 3 mm cases avoid overspeed and exceed the tracked material",
           "  limit. Test passive slide damping before changing the arm policy.",
           f"- The end withdraws at least {min(t['retreat_mm'] for t in rows):.2f} mm in all starts. Peak",
           f"  contact during the final half-second is {max(t['end_N'] for t in rows):.4f} N. The",
           f"  largest projection difference between raster sizes is {max(t['raster'] for t in rows):.5f}.","",
           "The 400 × 280 mm pants and 320 × 400 mm tee are idealized",
           "two-chart patterns. The spring law and contact thickness are",
           "hypotheses. Keep convergence, constitutive calibration and performance",
           "in new homes separate. F43d holds the same four 6 mm deeper starts",
           "under independent changes to mesh, clock, phase, pressure integration",
           "and seam stiffness. Retain the edge losses as controls.","",
           "## Reproduce","",
           "```bash","source scripts/env.sh",active[10]["replay"],active[11]["replay"],
           "python -m scripts.cut_report","```","",
           "[Runs](cutlift.csv) · [Each hand](cutsides.csv) · [Trial generator](../scripts/garment_trials.py) ·",
           "[Contact scoring](../robot/garment.py) · [Refinement plan](../scripts/cut_checks.py)","",
           f"Median throughput {np.median([q['steps_s'] for q in rows]):,.0f} steps/s. Total timed motion",
           f"{sum(q['wall_s'] for q in rows):.1f} s plus {sum(q['setup_s'] for q in rows):.1f} s of setup.","",
           *device_report(active),*sources(g),""]
    return "\n".join(text)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        g=groups(INPUTS)
        tables=results(g)
        for name,rows in zip(TABLES,tables,strict=True):
            write_table(E/(name+".csv"),rows)
        (E/"cutlift.md").write_text(report(g,tables))
        plot(g,tables)
