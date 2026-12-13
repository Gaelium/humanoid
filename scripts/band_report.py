"""F36f. Distinguish lost grips from surface penetration at fixed locations."""
import numpy as np
from robot.storage import Budget
from scripts import inset_band,inset_report
from scripts.cloth_report import groups,style,save,plt,COLORS,write_table,E,sources,device_report
from scripts.drive_sample import high,low

INPUTS=inset_report.INPUTS+" rackband"
REUSED=(41,61,120)
PROBES=sorted((*inset_band.DIST,*REUSED))
INTERIOR=(61,71,81)
FLAGS={"":"Pass","face_into_hand":"Face","face_into_hand slide":"Both",
       "contact lift slide":"Lost","slide":"Drift"}
HUES=dict(zip(FLAGS,("#197767","#9d4b2c","#61334c","#3d5d93","#b87915")))


def results(g):
    assert [r["initial"] for r in g["rackband"]]==list(inset_band.cases())
    records=[r for r in g["rackinset"] if r["initial"]["inset_mm"] in REUSED
             and r["initial"]["opening"]==.022]+g["rackband"]
    rows=[]
    for r in records:
        c,m=r["initial"],r["metrics"]
        d=inset_report.observation(r,g["rackpick"])
        a=m["at_lift"]
        h=m["interface"]
        assert d["opening_mm"]==22 and c["series"]["spring"]=="staged" and c["dt"]==1./48000.
        assert "diagonal" not in c and c["mesh"]==[25,19] and c["order"]==2
        assert "slide" in d["events"] or d["slide_mm"]<=12.
        assert (d["slide_mm"] is None)==(d["patch_size"]==0)
        assert abs(m["pair_speed_m_s"]*1000-m["peak_pair_mm_s"][0])<.001
        rows.append(dict(**d,source=r["batch"],mark=FLAGS[d["events"]],
                    load_before_min_N=min(a["mean_contact_N"]),load_hold_min_N=min(h["hold_normal_N"]),
                    peak_pair_mm_s=m["peak_pair_mm_s"][0],gap_min_mm=m["gap_min_mm"],
                    finger_min_mm=m["fingers_mm"],table_min_mm=m["table_mm"],
                    path_mm=max(h["path_mm"]),loaded_ms=min(h["loaded_ms"]),
                    spring_travel_mm=m["jaw_drive"][0]["deflection_mm"]))
    rows.sort(key=lambda v:(v["inset_mm"],v["layers"],v["plant"]))
    assert [(r["inset_mm"],r["layers"],r["plant"]) for r in rows]==[
        (d,l,p) for d in PROBES for l in (1,2) for p in ("M1","M6")]
    choices=[]
    for x in INTERIOR:
        q=dict(inset_mm=x)
        for label,offset in (("minus10",-10),("minus5",-5),("center",0),("plus5",5),("plus10",10)):
            z=[r for r in rows if r["inset_mm"]==x+offset]
            assert len(z)==4
            q[label]=sum(r["passed"] for r in z)
        choices.append(dict(**q,eligible=min(tuple(q.values())[1:])==4))
    return rows,choices


def plot(g):
    rows,_=results(g)
    fig=plt.figure(figsize=(12.0,7.1))
    fig.subplots_adjust(left=.116,right=.979,bottom=.125,top=.838,hspace=.50,wspace=.23)
    grid=fig.add_gridspec(2,2,height_ratios=[.85,1.2])
    a=fig.add_subplot(grid[0,:])
    b,c=(fig.add_subplot(grid[1,i]) for i in (0,1))
    fig.text(.04,.945,"A 5 mm change in hand position can lose the entire grip",fontsize=17,weight="bold")
    fig.text(.04,.89,"CUDA simulation    /    22 mm opening    /    flat unmarked cloth    /    40 new and 12 prior starts    /    no pose retries",color="#435c6e")
    from matplotlib.patches import Rectangle
    for j,r in enumerate(rows):
        x=j//4
        y=j%4
        a.add_patch(Rectangle((x-.482,y-.47),.964,.94,facecolor=HUES[r["events"]]))
        a.text(x,y,r["mark"],ha="center",va="center",color="white",weight="bold",fontsize=9.)
    a.set(yticks=range(4),yticklabels=["Single  ·  M1","Single  ·  M6","Double  ·  M1","Double  ·  M6"],
          xticks=range(len(PROBES)),xticklabels=[str(x)+("*" if x in REUSED else "") for x in PROBES],
          xlim=(-.52,len(PROBES)-.48),ylim=(3.52,-.52))
    a.grid(False)
    a.set_title("A    Inset from the free edge (mm)     /     * reused     /     equal spacing between tests",loc="left",fontsize=11)
    for layer,marker in [(1,"o"),(2,"^")]:
        for i,plant in enumerate(("M1","M6")):
            sub=[r for r in rows if r["layers"]==layer and r["plant"]==plant]
            for k,(ax,key) in enumerate(((b,"ridge_mm"),(c,"slide_mm"))):
                x=np.array([r["inset_mm"] for r in sub]) + (.56 if layer==2 else -.56) + .33*(2*i-1)
                y=np.array([r[key] if r[key] is not None else np.nan for r in sub])
                color=COLORS[0 if layer==1 else 2]
                ax.scatter(x,y,marker=marker,s=30,edgecolor=color,facecolor=color if i==0 else "white",zorder=3)
                for p,q,row in zip(x,y,sub):
                    if not row["passed"] and np.isfinite(q):
                        ax.plot(p,q,marker="x",markersize=8,mew=1.2,color="#ac452f",zorder=5)
                ax.set_xlim(38,123)
                ax.set_xticks([41,51,61,71,81,91,101,111,120])
                ax.set_xlabel("Inset (mm)")
                ax.set_ylabel("Height (mm)" if not k else "Travel (mm)")
    b.set_title("B    Ridge at liftoff",loc="left",fontsize=11)
    c.set_title("C    Maximum travel of the initial patch",loc="left",fontsize=11)
    c.axhline(12.,ls="--",color="#ad4f38",lw=1.)
    b.set_ylim(0,22)
    c.set_ylim(-.8,max(16.,high(rows,"slide_mm")+1.))
    fig.text(.045,.027,"Circle = single. Triangle = double. Filled = M1. Open = M6. Crosses mark failures. Offsets separate points. Lost grips have no patch travel.",fontsize=9.)
    save(fig,"band")


def report(g):
    rows,choices=results(g)
    fresh=[r for r in rows if r["source"]=="rackband"]
    misses=[r for r in fresh if r["mark"]=="Lost"]
    other=[r for r in fresh if r["mark"]!="Lost"]
    lower=[r for r in fresh if r["layers"]==2]
    assert len(misses)==4 and all(r["ridge_mm"]<6 and r["slide_mm"] is None and
        r["held_pct"]==r["raised_pct"]==0. and r["early_contact_pct"]==100. for r in misses)
    assert len([r for r in fresh if "face_into_hand" in r["events"]])==9
    assert not any(row["eligible"] for row in choices)
    lines=["# F36f · sensitivity to where the hand closes","",
        "![All placements, with pre-lift shape and travel](figures/band.svg)","",
        "No registered position passes its neighborhood on this flat table.",
        "A 22 mm opening passes 27/40 new attempts. Single-sheet pickup",
        f'passes {sum(r["passed"] for r in fresh if r["layers"]==1)}/20 and',
        f'separation of two coincident free layers passes {sum(r["passed"] for r in lower)}/20.',
        "Reuse 12 controls from [the earlier screen](inset.md) without",
        "adding them to those counts. All use accurate state, guided wrists,",
        "an unmarked 240 × 180 mm coupon and a continuous plane. No slots,",
        "panels, local pleats or prepared grasp points.","",
        "## Neighborhood requirement","",
        "| Center (mm) | −10 | −5 | 0 | +5 | +10 | Eligible |",
        "|---:|---:|---:|---:|---:|---:|---|"]
    for r in choices:
        x=("minus10","minus5","center","plus5","plus10")
        lines.append(f'| {r["inset_mm"]} | '+" | ".join(f'{r[k]}/4' for k in x)+
                     (" | Yes |" if r["eligible"] else " | No |"))
    lines+=["","The columns move the hand relative to the free edge, in mm.",
        "Each cell combines M1 and M6 on a single layer and on two.",
        "The 91 and 101 mm sites have successful ±10 mm samples but",
        "lack full intermediate coverage. Neither was a registered center.",
        "Do not select a new center after observing its outcomes.","",
        "## Distinguish a pinch from a lift","",
        "Face denotes the fabric intersection flag. Both adds more than",
        "12 mm of travel at the initial patch. Drift alone is labeled",
        "separately. These nine new geometry flags remain failures.",
        "Individual first triangles have yet to be checked on these starts.",
        "Lost denotes no sustained contact, lift or patch. These four cases",
        "include both motors on a single sheet at 66 and 86 mm. They had",
        "contact on both sides throughout the last 50 ms before lift but",
        f'only {low(misses,"ridge_mm"):.2f}–{high(misses,"ridge_mm"):.2f} mm of ridge height.',
        f'The lowest ridge on the other 36 was {low(other,"ridge_mm"):.2f} mm.',
        "This association depends on the discretization. It is unsafe to",
        "infer retention from an initial load alone.","",
        "| Distance | Passes | Highest ridge | Max travel | Max loaded path | Least raised | Lower rise | Lower drift |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for d in PROBES:
        z=[r for r in rows if r["inset_mm"]==d]
        fields=[high(z,k) for k in ("ridge_mm","slide_mm","path_mm")]
        lines.append(f'| {d} | {sum(r["passed"] for r in z)}/4 | '+" | ".join(f"{v:.3f}" for v in fields)+
            f' | {low(z,"raised_pct"):.2f}% | {high(z,"rise_mm"):.3f} | {high(z,"drift_mm"):.3f} |')
    lines+=["","Lengths are in mm. Travel tracks the maximum 90th percentile",
        "motion of nearby vertices in the hand frame from 2.08 to 3.35 s.",
        "Loaded path integrates the pressure-weighted relative speed while",
        "force is at least 0.05 N. The two measures can differ considerably.",
        "The travel maximum excludes missing patches. Raised is the minimum",
        "fraction of upper mass at least 25 mm above its initial low point",
        "during hold. Lower figures apply to double layers only.","",
        "## What to change","",
        "On the four placements from 81 through 111 mm spaced 10 mm apart,",
        "the patch travels under 0.2, over 11, under 0.2 and over 11 mm",
        "respectively. The triangulation repeats every 20 mm. F36o reverses",
        "its diagonals at fixed material and hand coordinates. F36p changes",
        "the resolution. Keep free length and boundary effects separate.",
        "Even a real central pinch would need a new carry and fold reference.","",
        "## Drive and contact limits","",
        "Peak values over the 40 new trials use the 116.333 g slides and",
        "the original Staged drive. No shaft or slide gate trips.","",
        "| Shaft mm/s | Slide mm/s | Float mm | Spring mm | Spring N | Shaft N m | Max RMS N m | Pad kPa |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|"]
    cols=("shaft_mm_s","slider_mm_s","float_mm","spring_travel_mm","spring_N","peak_Nm","rms_Nm","pressure_kPa")
    lines+=["| "+" | ".join(f"{high(fresh,k):.3f}" for k in cols)+" |","",
        "The slide rate is half the differential speed. Absolute finger",
        f'speed projected on the closing axis reaches {high(fresh,"max_mm_s"):.3f} mm/s,',
        "including common motion. Both single-layer misses at 86 mm exceed",
        "40 mm/s on this additional measurement. Keep them flagged.",
        f'The largest modeled motor limiting interval totals {high(fresh,"motor_limit_ms"):.2f} ms.',
        "No physical load, material or wet-friction calibration here.","",
        "[Every start](band.csv) and [all five placements per center](band_neighbors.csv).",
        "Regenerate with `python -m scripts.band_report`.","",
        *device_report(g["rackband"]),"",*sources(dict(rackband=g["rackband"])),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        g=groups(INPUTS)
        a,b=results(g)
        write_table(E/"band.csv",a)
        write_table(E/"band_neighbors.csv",b)
        style()
        plot(g)
        (E/"band.md").write_text(report(g))
