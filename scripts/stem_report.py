"""F37a. Transfer margin from all integrated poses at all three reaches."""
import numpy as np

from robot.storage import Budget
from robot.package import added_mass,pitch_moment
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources
from scripts.extended_hand import candidates
from scripts.loaded_report import entry
from scripts.stem_trials import HANDS

INPUTS="loadedhand stempilot"
LENGTHS=(151,155,159)


def geometry(d):
    """Audit the rounded closest pair in its recorded guide frame."""
    box=np.array(d["box_mm"])
    delta=np.array(d["cylinder_mm"])-box
    offset=np.array(d["cylinder_mm"])-d["center_mm"]
    axis=np.array(d["axis"])
    axis=axis/np.linalg.norm(axis)
    case=float(np.max(np.abs(box)-d["half_mm"]))
    end=abs(axis@offset)-.5*d["height_mm"]
    radius=np.linalg.norm(offset-axis*(axis@offset))-d["radius_mm"]
    upper=np.linalg.norm(delta)
    # Axis stored to six decimals over a 110 mm radius.
    assert max(case,end,radius)<.0002
    assert abs(d["upper_mm"]-upper)<.000003
    assert abs(d["upper_mm"]-d["lower_mm"]-d["uncertainty_um"]*.001)<.000002
    return upper


def observations(g):
    pilots=g["stempilot"]
    choose=candidates(g)
    rows=[]
    for r in pilots:
        src=g["loadedhand"][r["initial"]["matched_case"]]
        c=src["initial"]
        reach=LENGTHS[HANDS.index(r["design"])]
        assert dict(c,design=r["design"],guide_sweep=True,matched_case=src["case"])==r["initial"]
        m=r["metrics"]
        if reach==151:
            assert src["assets_sha256"]==r["assets_sha256"]
            assert src["metrics"]=={k:v for k,v in m.items() if k!="guide_sweep"}
            assert src["events"]==[k for k in r["events"] if not k.startswith("gap_")]
            assert all(src["event_s"][e]==r["event_s"][e] for e in src["events"])
        d=m["guide_sweep"]
        high=geometry(d)
        assert d["samples"]>0 and d["lower_mm"]<=d["upper_mm"]
        ext=(reach-151)*.001
        rows.append(dict(**entry(r),source=src["id"],matched_case=src["case"],reach_mm=reach,
                         selected=r["design"]==choose[c.get("cutback")],extra_g=4000*added_mass(ext),
                         extra_pitch_Nm=9.81*(pitch_moment(ext)-pitch_moment()),
                         check_upper_mm=high,**{k:v for k,v in d.items() if not isinstance(v,list)}))
    return sorted(rows,key=lambda r:(r["matched_case"],r["reach_mm"]))


def plot(g):
    rows=observations(g)
    fig,axs=plt.subplots(2,3,figsize=(13.65,7.9))
    fig.subplots_adjust(left=.073,bottom=.152,right=.971,top=.807,hspace=.54,wspace=.29)
    fig.suptitle("How far should the fingertips stand off the guide?",size=18,weight="bold",x=.032,y=.96,ha="left")
    fig.text(.034,.888,"Single assisted unload   /   12 matched starts at each reach   /   4 kHz distance bounds for the entire plate transfer")
    for ax,(key,title,units,limit) in zip(axs.ravel(),[
        ("lower_mm","Clearance lower bound","Distance (mm)",2.),
        ("slip_mm","Rim slip","Distance (mm)",10.),
        ("p05","Grip during transport","Retention ratio",1.5),
        ("duty_ratio","Whole-motion duty","Fraction of allowance",None),
        ("duration_s","Time to finish","Time (s)",None),
        ("closest_s","Closest sampled pair","Time in motion (s)",None)],strict=True):
        for i in range(12):
            sub=rows[i*3:i*3+3]
            assert [r["reach_mm"] for r in sub]==list(LENGTHS)
            color=COLORS[2 if sub[0]["face"]=="Step" else 0]
            x=np.array(LENGTHS)+.06*(i-5.5)
            y=[r[key] for r in sub]
            ax.plot(x,y,lw=.85,c=color,alpha=.50)
            for j,r in enumerate(sub):
                ax.plot(x[j],y[j],"os"[int(r["face"]=="Step")],mfc=color if r["passed"] else "white",
                        mew=1.2,mec=color,ms=4.5)
        if limit:
            ax.axhline(limit,color=COLORS[1],ls="--",lw=1.)
        ax.set(title=title,xticks=LENGTHS,xlim=(150,160),ylabel=units)
        ax.ticklabel_format(style="plain",axis="y",useOffset=False)
        if limit:
            ax.set_ylim(bottom=0.)
    fig.text(.035,.065,"Wrist-to-grasp distance in mm on every horizontal axis. Lines connect the same case. Open marks failed. Horizontal offsets separate coincident starts.",size=9.5)
    fig.text(.035,.025,"●  Full face",color=COLORS[0],weight="bold")
    fig.text(.155,.025,"■  Stepped face",color=COLORS[2],weight="bold")
    fig.text(.322,.025,"155 mm is the shortest passing reach for both faces. Slip still matters on the stepped one.",size=9.5)
    save(fig,"stem")


def report(g):
    rows=observations(g)
    write_table(E/"stem.csv",rows)
    plot(g)
    lines=["# Give the fingertips another 4 mm","",
           "[36 runs](stem.csv) · [Prior full regression](loaded.md) · [Fingertip design](../design/gripper.md)","",
           "![Unloading with longer fingertips](figures/stem.svg)","",
           "## F37a · one unload from an assisted dishwasher","",
           "All twelve 151 mm controls reproduce the MJCF, measurements,",
           "prior flags and event times in F34j. We record extra distance",
           "bounds without modifying the dynamics. The six margin failures",
           "also have an upper bound below 2 mm. None has measured guide",
           "force. A near miss can be repeatable even if contact is absent.","",
           "Extend each 24 mm stem at unchanged cross section. Keep",
           "8 mm overlap with its pad. Each extra 4 mm adds 7.33 g",
           "per slide, 29.33 g over both hands. The table shows the",
           "extra static pitch moment per horizontal hand excluding the",
           "object. The simulated arm also carries that object, whose",
           "grasp is farther from the wrist. Keep the same dish, surface,",
           "guide, drive, spring, load limits and motion targets.","",
           "| Face | Reach mm | Pass | Minimum lower mm | Worst slip mm | Lowest P05 | Peak duty | Slowest s | Added pitch N m |",
           "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for face in ("Full","Step"):
        for reach in LENGTHS:
            part=[r for r in rows if r["face"]==face and r["reach_mm"]==reach]
            def val(k,fn=max):
                return fn(r[k] for r in part)
            lines+=[f"| {face} | {reach} | {sum(r['passed'] for r in part)}/6 | "
                    f"{val('lower_mm',min):.3f} | {val('slip_mm'):.3f} | {val('p05',min):.3f} | "
                    f"{val('duty_ratio'):.4f} | {val('duration_s'):.3f} | {val('extra_pitch_Nm'):.4f} |"]
    lines+=["","Both faces qualify at 155 mm for this first screen.",
           "Choose the shortest passing option for the next task matrix.",
           "The 159 mm variant reduced peak slip on the stepped hand.",
           "Retain it as a comparison. More reach does not always improve",
           "the minimum gap. The closest instant can move by about 15 s",
           "as the trajectory changes. Verify on a second seed, the reverse",
           "transfer, the loaded cleaning tools and cloth before machining.","",
           "## What was measured","",
           "The CSV gives the original bound at 200 Hz and the interval",
           "at every integration step of the plate transfer. For each",
           "observed pose a separating plane bounds the distance below.",
           "A point in the moving guide and a point in the plate bound",
           "it above. Minimize over samples on each side. The raw record",
           "preserves the transform and closest point pair. Rechecking",
           "the logged frame allows 0.0002 mm in the shapes for rounding",
           "of the unit vector. The maximum computed interval width is",
           f"{max(r['uncertainty_um'] for r in rows):.3f} µm across {sum(r['samples'] for r in rows):,} samples.",
           "This constrains only the discretized trajectory. Housing play,",
           "flex, printed geometry and motion between steps remain open.","",
           "| Prior case | Mode | Face | Motor | Lower to upper at 151 mm | At 155 mm | At 159 mm |",
           "|---:|---|---|---|---:|---:|---:|"]
    for i in range(0,36,3):
        r=rows[i]
        bounds=" | ".join(f"{s['lower_mm']:.4f}–{s['upper_mm']:.4f}" for s in rows[i:i+3])
        lines.append(f"| {r['matched_case']} | {r['mode']} | {r['face']} | {r['motor']} | {bounds} |")
    lines+=["","No evidence of generalization follows from one object and",
           "one rack layout. Rebuild with `python -m scripts.stem_report`.",
           "A process termination kept all unfinished attempts as separate",
           "records and the resumed cases used the original code snapshot.","",
           *sources(dict(stempilot=g["stempilot"]))]
    (E/"stem.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        report(groups(INPUTS))
