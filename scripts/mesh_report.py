"""F36d. Separate changes in integration, contact quadrature and cloth mesh."""
from collections import Counter

import numpy as np
from robot.storage import Budget
from scripts.bite_report import entry
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources,device_report,NUMERICAL
from scripts.shaft_step import PICKS,LEVELS

INPUTS="rackpick rackmesh"
LABELS=("48 kHz · 10 mm · Q2","96 kHz · 10 mm · Q2","96 kHz · 10 mm · Q4","96 kHz · 5 mm · Q2")
CHANGES=((0,1,"Clock"),(1,2,"Pressure samples"),(2,3,"Mesh and samples"),(1,3,"Mesh only"))
FIELDS=(("hold_min_mm",5.,"height"),("raised_pct",5.,"mass"),("held_pct",5.,"hold"),
        ("slide_mm",2.,"drift"),("lower_rise_mm",2.,"lower lift"),("lower_drift_mm",2.,"lower drift"),
        ("slider_mm_s",2.,"speed"),("force_N",None,"closing"),("down_N",None,"vertical"),("spring_N",None,"spring"))


def check(x,y,title):
    assert x["case"]==y["case"] and x["layers"]==y["layers"]
    flags=[]
    identical=x["passed"]==y["passed"] and set(x["events"].split())==set(y["events"].split())
    if not identical:
        flags.append("gates")
    if x["numerical"] or y["numerical"]:
        flags.append("numerical stop")
    out=dict(first=x["id"],second=y["id"],case=x["case"],comparison=title,same=identical,
             both=x["strict_pass"] and y["strict_pass"],no_patch=x["slide_mm"] is y["slide_mm"] is None)
    for key,limit,label in FIELDS:
        a,b=x[key],y[key]
        change=None if None in (a,b) else b-a
        out["change_"+key]=change
        if change is None:
            if not (a is b is None and (key=="slide_mm" or (x["layers"]==1 and key.startswith("lower")))):
                flags.append(label)
        elif abs(change)>(limit if limit is not None else max(.5,.20*abs(a)))+1.e-9:
            flags.append(label)
    return dict(**out,issues=" / ".join(flags),agreement=not flags,qualifies=out["both"] and not flags)


def results(g):
    change=g["rackmesh"]
    assert len(g["rackpick"])==48 and len(change)==33
    rows=[]
    comparisons=[]
    for j,k in enumerate(PICKS):
        old=g["rackpick"][k]
        subset=[]
        for i,r in enumerate([old]+change[j::len(PICKS)]):
            c=r["initial"]
            expected=old["initial"] if i==0 else {**old["initial"],"dt":1/96000,"matched_case":k,**LEVELS[i-1]}
            assert expected==c and c["layers"] in (1,2) and c["series"]["plant"] in ("m1","m6")
            assert c["device"]=="cuda:0" and r["performance"]["cuda_interval_ms"]>0.
            x=entry(r,old)
            subset.append(dict(**x,level=i,frequency_khz=round(1.e-3/c["dt"]),order=c["order"],
                        mesh_mm=round(1000*c["size"][0]/(c["mesh"][0]-1)),vertices=int(np.prod(c["mesh"]))*c["layers"],
                        numerical=bool(set(r["events"]).intersection(NUMERICAL)),both_ms=r["metrics"]["top_contact_ms"],
                        jaw_indent_mm=r["metrics"]["jaw_indent_mm"],min_area_ratio=r["metrics"]["area_ratio_min"],
                        path_left_mm=r["metrics"]["interface"]["path_mm"][0],
                        path_right_mm=r["metrics"]["interface"]["path_mm"][1],
                        original_left=r["metrics"]["interface"]["initial_load_fraction"][0],
                        original_right=r["metrics"]["interface"]["initial_load_fraction"][1]))
        rows+=subset
        comparisons.extend(check(subset[u],subset[v],label) for u,v,label in CHANGES)
    return rows,comparisons


def plot(g):
    rows,_=results(g)
    fig,axes=plt.subplots(2,3,figsize=(14.5,8.7))
    fig.subplots_adjust(left=.066,right=.978,top=.795,bottom=.182,wspace=.31,hspace=.48)
    fig.suptitle("When does a pinch survive refinement?",ha="left",x=.033,y=.96,size=18,weight="bold")
    fig.text(.036,.895,"One free piece or two aligned pieces    /    Matched hand and command by case    /    Unbroken tabletop    /    109 g slides")
    panels=(("hold_min_mm","Height throughout hold","mm",40.),("slide_mm","Grip patch drift","mm",12.),
            ("raised_pct","Mass raised","%",5.),("force_N","Peak closing effort","N",None),
            ("slider_mm_s","Fastest slide","mm/s",40.),("lower_rise_mm","Unwanted lift of second piece","mm",None))
    for ax,(key,title,unit,level) in zip(axes.flat,panels,strict=True):
        eligible=[i for i in PICKS if key!="lower_rise_mm" or any(r["case"]==i and r["layers"]==2 for r in rows)]
        for j,i in enumerate(eligible):
            z=[r for r in rows if r["case"]==i]
            if j%2==0:
                ax.axvspan(j-.5,j+.5,fc="#edf1f4",ec="none",zorder=0)
            for r in z:
                k=r["level"]
                x=j+(k-1.5)*.215
                val=r[key]
                col=COLORS[(2,3,1,0)[k]]
                if val is None:
                    assert key=="slide_mm"
                    ax.plot(x,-5.,"x",color=col,ms=4,mew=1.25)
                else:
                    ax.plot(x,val,marker=("o","s","D","^")[k],ms=5.,mec=col,
                            mfc=col if r["strict_pass"] else "white",mew=1.1)
        if level is not None:
            ax.axhline(level,lw=.95,ls="--",c="#864f51")
        ax.set(title=title,ylabel=unit,xlim=(-.5,len(eligible)-.5),xticks=range(len(eligible)),xticklabels=eligible)
    for i,label in enumerate(LABELS):
        fig.text(.04+.238*i,.103,label,color=COLORS[(2,3,1,0)[i]],weight="bold")
    fig.text(.04,.057,"Cases 4 and 28 touch an edge. All others start at the center. Filled marks pass. Crosses below zero indicate that no material patch was acquired.",fontsize=9.4)
    fig.text(.04,.023,"Q2 and Q4 change the pressure samples on each triangle. Dashed lines mark task limits. Selected development trials on the GPU with a guided wrist.",fontsize=9.4)
    save(fig,"mesh")


def count(rows,key):
    return f"{sum(r[key] for r in rows)}/{len(rows)}"


def report(g):
    rows,pairs=results(g)
    plot(g)
    write_table(E/"mesh.csv",rows)
    write_table(E/"mesh_pairs.csv",pairs)
    def pick(i):
        return [r for r in rows if r["case"]==i]
    def history(i):
        return [r for r in pairs if r["case"]==i]
    agree=[i for i in PICKS if all(z["qualifies"] for z in history(i)[:3])]
    passing=[i for i in PICKS if all(z["strict_pass"] for z in pick(i))]
    def display(seq):
        return ", ".join(str(k) for k in seq) or "none"
    lines=["# Is the motorized pickup numerically repeatable?","",
        "![Height, patch drift, retained mass, effort, speed and lower lift by case](figures/mesh.svg)","",
        "## F36d · 11 matched starts at four resolutions","",
        f"Cases passing all four motion screens were {display(passing)}.",
        f"Cases also clearing every adjacent numerical comparison were {display(agree)}.",
        "Passing the lift at several resolutions is insufficient to",
        "establish where the cloth sits in the pinch or what load the",
        "transmission will carry. The four settings share initial geometry,",
        "one or two free pieces on a continuous surface, the actuator",
        "model, 109 g slides, drive timing, 0.78 hand friction, the",
        "material proxy and the guided wrist path. The contact search",
        "is refreshed every five steps, so doubling the step rate also",
        "doubles refresh frequency. The original case numbers refer to",
        "[the motorized pinch test](bite.md). No prepared grasp point.","",
        "Q2 and Q4 change face pressure sampling. The last adjacent",
        "comparison halves the mesh edge length and returns to Q2",
        "for similar nominal pressure sample spacing. The final table",
        "row also compares the two meshes at Q2 and 96 kHz directly.",
        "The additional comparison is diagnostic. It does not replace",
        "the registered sequence. Each trial uses a 240 × 180 mm proxy.",
        "Upper material height is the least observed peak in the hold",
        "interval. A missing patch has no drift estimate.","",
        "| Comparison | Same flags | Agreement | Both pass | Both plus agreement | Disagreements |",
        "|---|---:|---:|---:|---:|---|"]
    for a,b,label in CHANGES:
        subset=[x for x in pairs if x["comparison"]==label]
        issues=Counter(e for r in subset if r["issues"] for e in r["issues"].split(" / "))
        cells=" | ".join(count(subset,k) for k in ("same","agreement","both","qualifies"))
        flags=", ".join(f"{k} ×{v}" for k,v in issues.items()) or "—"
        lines.append(f"| {label} | {cells} | {flags} |")
    lines+=["","Agreement requires the same pass and event set. Thresholds",
        "are 5 mm held height, 5 percentage points raised mass and",
        "bilateral hold, 2 mm patch drift and lower-piece rise and",
        "drift, 2 mm/s peak slide speed and the larger of 0.5 N or",
        "20% of the preceding load for peak closing, vertical and",
        "spring forces. Two missing patches can agree on other signals.",
        "A failed control cannot qualify. A patch disappearing counts",
        "against drift. Both pass also checks each finger at 40 mm/s.",
        "Counts of issues overlap. [All 44 paths](mesh.csv) and",
        "[44 comparisons](mesh_pairs.csv) retain all events.","",
        "## What changed under the same command?","",
        "| Original | Tip | Motor | Pieces | Gap mm | Height, mm | Drift, mm | Slide speed, mm/s |",
        "|---:|---|---|---:|---:|---|---|---|"]
    for i in PICKS:
        z=pick(i)
        m=z[0]
        def pattern(key):
            return " / ".join(f"{r[key]:.2f}" if r[key] is not None else "—" for r in z)
        lines.append(f"| {i} | {m['face']} | {m['motor']} | {m['layers']} | {m['opening_mm']} | "
                     f"{pattern('hold_min_mm')} | {pattern('slide_mm')} | {pattern('slider_mm_s')} |")
    lines+=["","Columns with four values follow the order in the figure.",
        "Only cases 4 and 28 approach at the edge. Negative height",
        "can occur under slight compression relative to the starting",
        "height. The drift estimate tracks a material neighborhood",
        "selected at contact. Its membership can change with resolution.",
        "Check measured relative sliding and patch identity separately",
        "before labeling every drift change as physical slip.","",
        "### Full-width, two pieces, M1 at 36 mm (case 37)","",
        "| Setting | Result | Height mm | Held % | Lower rise mm | Peak closing N | Contact P kPa |",
        "|---|---|---:|---:|---:|---:|---:|"]
    for r in pick(37):
        lines.append(f"| {LABELS[r['level']]} | {r['events'] or 'pass'} | {r['hold_min_mm']:.2f} | "
                     f"{r['held_pct']:.1f} | {r['lower_rise_mm']:.3f} | {r['force_N']:.3f} | {r['pressure_kPa']:.2f} |")
    lines+=["","Changing quadrature alone rescues the full-width center in",
        "this selected trial. The same method at finer resolution also",
        "changes the estimate of how far the cloth travels inside the",
        "fingers. At the edge, case 4 exceeds 40 mm/s on the 5 mm mesh.",
        "Repeat with an independently verified contact search, inspect",
        "the first triangle entering each pad and bound the load against",
        "measured cotton before recommending a finger geometry.","",
        "### Exploratory check of case 40","",
        "The original patch uses vertices within 2 mm of either pad",
        "beyond the cloth radius at 2.08 s. Drift is the largest sampled",
        "90th percentile of their displacement relative to the moving",
        "finger midpoint. The independent contact path integrates the",
        "magnitude of local tangential speed weighted by instantaneous",
        "normal force on each loaded pad between 2.08 and 3.35 s.",
        "The final column is the smaller fraction of hold force at",
        "samples with normal force above 0.1 mN during 2.06–2.10 s.",
        "This is a comparison within each run. Material IDs need to be",
        "matched across meshes before attributing the difference.","",
        "| Setting | Patch vertices | Drift mm | Left path mm | Right path mm | Original fraction |",
        "|---|---:|---:|---:|---:|---:|"]
    for r in pick(40):
        lines.append(f"| {LABELS[r['level']]} | {r['patch_size']} | {r['slide_mm']:.3f} | "
                     f"{r['path_left_mm']:.3f} | {r['path_right_mm']:.3f} | "
                     f"{min(r['original_left'],r['original_right']):.4f} |")
    lines+=["","### Timing by resolution","",
        "| Setting | Pass | Numerical flags | Positions per layer | Median steps/s | Median sim s/s | Peak process MiB |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for k,label in enumerate(LABELS):
        z=[r for r in rows if r["level"]==k]
        lines.append(f"| {label} | {count(z,'strict_pass')} | {count(z,'numerical')} | {z[0]['vertices']//z[0]['layers']} | "
                     f"{np.median([r['steps_s'] for r in z]):.0f} | {np.median([r['sim_s_per_s'] for r in z]):.4f} | "
                     f"{max(r['peak_process_mib'] for r in z):.0f} |")
    lines+=["","Device totals below cover the 33 new trials. The first",
        "row of timings reuses the original 11 starts. Regenerate",
        "with `python -m scripts.mesh_report`.","",*device_report(g["rackmesh"]),
        *sources(dict(rackmesh=g["rackmesh"]))]
    (E/"mesh.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        style()
        report(groups(INPUTS))
