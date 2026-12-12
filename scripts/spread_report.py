"""F27. Free fall, control subtraction and refinement on the uninterrupted table."""
import json
import numpy as np

from robot.storage import Budget
from scripts.cloth_report import groups,perf,write_table,style,E,plt,COLORS,save,sources,device_report
from scripts.fold_views import compare

INPUTS="wrinkle wrinklecpu benddrop spreadgrip spreadstep spreadfilm"
ORDER=(0,3,4,5,6,9,10)
SETTINGS=("48 kHz","96 kHz","Order 4","5 mm")
HANDS=("Hover","Lift only","Full R8","Short R8","Locked","Powered")


def group(r):
    c=r["initial"]
    if c["model"]=="loose":
        return "Overlap" if "overlap" in c else "Wave"
    if c.get("hover"):
        return HANDS[0]
    if c["end_span"]==c["half_span"]:
        return HANDS[1]
    if c["gripper"]=="round":
        return HANDS[3 if "shoe_span" in c else 2]
    return {"fixed":HANDS[4],"roller":HANDS[5]}[c["gripper"]]


def condition(r):
    c=r["initial"]
    return SETTINGS[3 if c["mesh"][0]==49 else 2 if c.get("order")==4 else int(c["dt"]<1/50000)]


def valid_motion(r):
    m=r["metrics"]
    return "tracking_mm" in m and min(m["patch_size"])>0


def refinement(a,b):
    """Keep a missing patch or an early stop from reading as zero slip."""
    m,n=a["metrics"],b["metrics"]
    exclude=("dt","mesh","order")
    def inputs(r):
        return {k:v for k,v in r["initial"].items() if k not in exclude}
    assert inputs(a)==inputs(b)
    if "projection" not in m or "projection" not in n:
        return ["source stopped" if "projection" not in m else "repeat stopped"]
    changes=[]
    if a["events"] or b["events"]:
        changes.append("gates")
    if abs(m["drop"]["coverage"]-n["drop"]["coverage"])>.02:
        changes.append("drop")
    if abs(m["projection"]-n["projection"])>.02:
        changes.append("cover")
    if not a["initial"].get("hover"):
        if not valid_motion(a) or not valid_motion(b):
            changes.append("patch")
        elif max(abs(x-y) for x,y in zip(m["tracking_mm"],n["tracking_mm"],strict=True))>2.:
            changes.append("motion")
    if max(abs(m[k]-n[k]) for k in ("hem_span_mm","far_span_mm"))>5.:
        changes.append("span")
    if abs(m["peak_jaw_N"]-n["peak_jaw_N"])>.20*m["peak_jaw_N"]:
        changes.append("load")
    return changes


def control(r,g):
    if r["initial"]["model"]=="loose":
        return None
    pool=g["spreadstep"] if r["batch"]=="spreadstep" else g["spreadgrip"]
    matches=[x for x in pool if group(x)=="Hover" and condition(x)==condition(r)
             and x["initial"]["drop_case"]==r["initial"]["drop_case"]]
    assert len(matches)==1
    return matches[0]


def pair(v,i):
    return v[i] if v is not None else None


def item(r,g):
    c,m=r["initial"],r["metrics"]
    loose=c["model"]=="loose"
    fall=m if loose else m.get("drop",{})
    finished="projection" in m
    h=control(r,g)
    advantage=100.*(m["projection"]-h["metrics"]["projection"]) if finished else None
    active=group(r) in HANDS[2:]
    clean=active and finished and not r["events"] and not h["events"] and advantage>=20. and m["gain_pp"]>=20.
    defects=[]
    if r["batch"]=="spreadstep":
        defects=refinement(g["spreadgrip"][ORDER[r["case"]%7]],r)
    data=dict(id=r["id"],batch=r["batch"],case=r["case"],outcome=r["outcome"],events=" ".join(r["events"]),
              group=group(r),seed=c["seed"],bend=c["bend"],incline=c["incline"],overlap=c.get("overlap"),
              amplitude=c.get("amplitude"),flip=c.get("flip"),drop_case=c.get("drop_case"),
              setting=condition(r),mesh_mm=1000*c["size"][0]/(c["mesh"][0]-1),order=c.get("order"),
              hz=round(1./c["dt"]),device=c["device"],hover_id=h["id"] if h else None,
              advantage_pp=advantage,control_pass=clean,defects=" ".join(defects))
    for key in ("coverage","hem_span_mm","far_span_mm","span_mm","height_mm","hem_height_mm","far_height_mm",
                "end_speed95_m_s","raster"):
        data["start_"+key]=fall.get(key)
    for key in ("initial_strain","edge_strain","peak_point_N","pressure_kPa","drop_contact_N","precontact_N",
                "projection","gain_pp","height_mm","hem_span_mm","far_span_mm","end_speed95_m_s","raster",
                "peak_jaw_N","peak_down_N","peak_torque_Nm","jaw_indent_mm","pair_speed_m_s","resultant_N",
                "first_all_s","carry_fraction","longest_gap_ms","finger_gap_mm","retreat_mm","stop_s"):
        value=m.get(key)
        if isinstance(value,list):
            value=min(value)
        data[key]=value
    for key in ("corners_mm","tracking_mm","carry_motion_mm","patch_size","hold_min_mm","hold_fraction"):
        for i in (0,1):
            data[f"{key}_{i}"]=pair(m.get(key),i)
    for i in (0,1):
        data[f"drop_corner_mm_{i}"]=pair(fall.get("corners_mm"),i)
    data.update(perf(r))
    return data


def series(g,i):
    return [g["spreadgrip"][i]]+[g["spreadstep"][j*7+ORDER.index(i)] for j in range(3)]


def plot(g):
    fig,(a,b,d)=plt.subplots(1,3,figsize=(14.1,5.8),width_ratios=[.85,1.,.98])
    fig.subplots_adjust(left=.06,right=.974,bottom=.24,top=.76,wspace=.32)
    fig.text(.029,.91,"A flat finish can hide a failed grasp",weight="bold",fontsize=19)
    fig.text(.03,.845,"240 × 320 mm free sheet    /    3 mm nominal thickness    /    compliant driven slides    /    unmodified table")
    for name,clr,label in (("wrinkle",2,"12 waves"),("benddrop",0,"16 overfolds")):
        for r in g[name]:
            x,y=np.array(r["metrics"]["area_history"])[:,:2].T
            a.plot(x,y*100,color=COLORS[clr],lw=1.35,alpha=.70,label=label if r["case"]==0 else None)
    a.set(title="1    Free fall",ylabel="Projected area (% of flat)",ylim=(29,104),xlim=(0.,2.),
          xlabel="Time (s)")
    a.axhline(90.,ls="--",lw=.8,color="#738696")
    a.legend(loc="center right",bbox_to_anchor=(1.,.66),frameon=False,fontsize=9)
    for i,clr in ((6,3),(7,1),(9,2),(10,0)):
        r=g["spreadgrip"][i]
        x,y=np.array(r["metrics"]["spread_history"])[:,:2].T
        b.plot(x,y*100,lw=1.8,color=COLORS[clr],label=group(r))
    b.axvspan(7.6,9.4,color="#ede6d9",zorder=-1)
    b.axhline(90.,ls="--",lw=.8,color="#738696")
    b.set(title="2    Reverse overfold",ylabel="Projected area (% of flat)",ylim=(48,104),xlim=(0.,14.7),
          xlabel="Time from drop (s)")
    b.text(8.5,51.5,"Pull",ha="center",color="#6d5737",fontsize=9)
    b.legend(frameon=True,edgecolor="none",framealpha=1.,fontsize=9,loc="upper left")
    for i,clr,mark in ((9,2,"s"),(10,0,"o")):
        x=np.arange(4)+(.07 if i==10 else -.07)
        rr=series(g,i)
        y=[100*r["metrics"]["projection"] for r in rr]
        d.plot(x,y,color=COLORS[clr],lw=1.2,label=group(rr[0]),alpha=.85)
        for j,r in enumerate(rr):
            d.scatter(x[j],y[j],marker=mark,s=55,facecolor="white" if r["events"] else COLORS[clr],
                      edgecolor=COLORS[clr],linewidths=1.6,zorder=4)
    d.axhline(90.,ls="--",lw=.8,color="#738696")
    d.set(title="3    Same pull under refinement",ylabel="Final area (% of flat)",ylim=(48,104),xlim=(-.42,3.45))
    d.set_xticks(np.arange(4),["Base","½ step","Denser\ncontact","Finer\ncloth"],fontsize=9)
    d.legend(frameon=False,loc="lower left",fontsize=9)
    fig.text(.03,.050,"Panel 3     Filled marks pass all gates. Open marks fail at least one. The shorter R8 is 44 mm wide. The locked cylinders do not spin.",fontsize=10)
    save(fig,"spread")


def checks(g):
    assert [len(g[n]) for n in INPUTS.split()]==[12,1,16,12,21,4]
    assert [group(r) for r in g["spreadgrip"]]==list(HANDS)*2
    assert g["wrinkle"][1]["assets_sha256"]==g["wrinklecpu"][0]["assets_sha256"]
    assert all(group(r) in HANDS for r in g["spreadstep"])
    for i,r in enumerate(g["spreadstep"]):
        assert condition(r)==SETTINGS[1+i//7]
    clips=json.loads((E/"spreadfilm.json").read_text())
    for a,i,v in zip(g["spreadfilm"],(2,3,10,4),clips,strict=True):
        b=g["spreadgrip"][i]
        assert a["id"]==v["id"] and b["id"]==v["repeat_of"]
        assert all(v[k]==value for k,value in compare(a,b).items())
    return clips


def cell(value):
    return f"{value:.2f}" if value is not None else "—"


def pct(x,key):
    return cell(100*x[key] if x[key] is not None else None)


def movements(x):
    m=x["metrics"]
    if not valid_motion(x):
        return "—"
    return cell(max(m["tracking_mm"]))


def report(g):
    clips=checks(g)
    rows=[r for name in INPUTS.split() for r in g[name]]
    tab=[item(r,g) for r in rows]
    write_table(E/"spread.csv",tab)
    plot(g)
    first=g["spreadgrip"]
    extra=g["spreadstep"]
    active=lambda rows:[r for r in rows if group(r) in HANDS[2:]]
    winners=lambda rows:[r for r in active(rows) if item(r,g)["control_pass"]]
    intact=lambda rows:[r for r in active(rows) if r["metrics"].get("projection",0.)>=.90]
    assert [[r["case"] for r in winners(x)] for x in (first,extra)]==[[10],[5,19]]
    assert not any(c["within"] for c in clips)
    assert not any(all(not refinement(first[i],r) for r in series(g,i)[1:]) for i in ORDER[1:] if i!=6)
    a,b=g["wrinkle"][1],g["wrinklecpu"][0]
    assert all("flat" in r["events"] for r in g["wrinkle"])
    ramp=min(r["metrics"]["coverage"] for r in g["wrinkle"])
    live=[x for x in tab if x["group"] in HANDS and x["projection"] is not None]
    assert all(x["drop_contact_N"]<=.001 for x in live)
    fall=[x for x in tab if x["batch"]=="benddrop"]
    starts=[x for x in tab if x["batch"]=="spreadstep" and "input" in x["events"]]
    assert all(x["events"] in ("","settle") for x in fall)
    assert len(starts)==4 and all(x["start_end_speed95_m_s"]>.05 for x in starts)
    lines=["# A flat finish can hide a failed grasp","",
        "[All scored trials](spread.csv) · [Recorded repeats](spreadfilm.json) · [Protocol](../paper/experiments.md)","",
        "![Free drop, reverse pull and sensitivity](figures/spread.svg)","",
        "## F27a–b · make the cloth need spreading","",
        f"All {len(g['wrinkle'])} unrestrained waves flattened to at least {ramp*100:.2f}%",
        "projected coverage without any hand. They fail the nonflat start",
        "requirement. The matched CPU and GPU case (seed 55000, 1.30 rad)",
        f"finished at {b['metrics']['coverage']*100:.3f}% and {a['metrics']['coverage']*100:.3f}%.",
        f"The 48 kHz solver ran at {b['performance']['steps_s']:.0f} steps/s on",
        f"CPU and {a['performance']['steps_s']:.0f} steps/s on CUDA",
        f"({a['performance']['steps_s']/b['performance']['steps_s']:.1f}× in this single pair).",
        "Agreement on a flat endpoint is a weak check of transient dynamics.","",
        "Dropping a full-width overfold made both orientations available",
        "without a table fixture. The softer bending prior remained exploratory.",
        "The two unskewed 25 mm starts used for manipulation were selected",
        "on this screen. All drops had 2 s to settle.","",
        "| Bending (mN m) | Valid starts | Coverage range (%) | Highest speed p95 (mm/s) |",
        "|---:|---:|---:|---:|"]
    for bend in (.04,.01):
        subset=[x for x in fall if abs(x["bend"]*1.e3-bend)<1.e-9]
        cov=[x["start_coverage"]*100 for x in subset]
        lines.append(f"| {bend:.2f} | {sum(x['outcome']=='pass' for x in subset)}/{len(subset)} | "
                     f"{min(cov):.2f}–{max(cov):.2f} | {max(x['start_end_speed95_m_s']*1000 for x in subset):.2f} |")
    lines+=["","## F27c · how much of the spread came from the hands?","",
        f"{len(intact(first))}/{len(active(first))} active trials reached 90% coverage.",
        f"Only {len(winners(first))} passed the full grip, lift, slide, contact, speed,",
        "withdrawal and settling gates and gained at least 20 points against",
        "both the 2 s reading and the suspended control. The winner used",
        "a locked 9 mm radius cylinder pair at each wrist on the reverse drop.",
        "Its suspended control stayed folded. Neither lift-only case passes.",
        "All completed runs measured at most 0.001 N of hand contact in",
        "the first 2 s. No pose, velocity, or contact history was reset.","",
        "Coverage and difference from the paired untouched endpoint are in",
        "percent and percentage points. Motion is the worse hand's early",
        "pickup displacement in mm relative to the grasp center. An absent",
        "patch makes displacement undefined. The slide check still fails.","",
        "| Run | Drop | Hand | Start | Final | vs hover | Motion | Gate failures |",
        "|---|---|---|---:|---:|---:|---:|---|"]
    for r in first:
        x=item(r,g)
        lines.append(f"| {r['case']} | {'Reverse' if x['flip'] else 'First'} | {x['group']} | "
                     f"{pct(x,'start_coverage')} | {pct(x,'projection')} | {cell(x['advantage_pp'])} | "
                     f"{movements(r)} | {x['events'] or 'pass'} |")
    speeds=[1000*x["start_end_speed95_m_s"] for x in starts]
    lines+=["","## F27d · agreement under refinement","",
        "At 96 kHz use the baseline pressure samples, then denser pressure",
        "on the same 10 mm material and finally baseline pressure order on",
        "a 5 mm mesh. Every change is measured against the original 48 kHz",
        "run. No active hand passed the full four-setting comparison.",
        f"Of {len(active(extra))} active refinements, {len(intact(extra))} reached 90% area and",
        f"{len(winners(extra))} passed all checks. Five of the six suspended controls passed.","",
        f"First orientation, 5 mm mesh. The speed p95 at 2 s was {min(speeds):.2f}–{max(speeds):.2f}",
        "mm/s across the four trials. All exceed 50 mm/s, including",
        "the suspended control. Two later flat placements failed only",
        "this input check. Leave them failed. The sheet continued to evolve.",
        "A stopped powered roller run and its half-step counterpart both",
        f"ended at {first[5]['metrics']['stop_s']:.2f} s, during closure.",
        "The two denser alternatives ran to completion but violated contact checks.","",
        "| Case | Source | Change | Final area % | vs hover | Motion mm | Peak jaw N | Run flags | Disagreements |",
        "|---:|---:|---|---:|---:|---:|---:|---|---|"]
    assert first[5]["metrics"]["stop_s"]==extra[3]["metrics"]["stop_s"]
    for r in extra:
        x=item(r,g)
        lines.append(f"| {r['case']} | {ORDER[r['case']%7]} | {x['setting']} | {pct(x,'projection')} | "
                     f"{cell(x['advantage_pp'])} | {movements(r)} | {cell(x['peak_jaw_N'])} | "
                     f"{x['events'] or 'pass'} | {x['defects'] or 'within'} |")
    lines+=["","The gates column flags any pair with a failure. Drop and cover denote",
        "differences above 2 percentage points. Span is a difference over",
        "5 mm at either hem. Motion is a change over 2 mm at either",
        "grasp. Load is a difference above 20% of the source peak.",
        "The two winning refinements use the 44 mm R8 on the reverse",
        "drop, with a failed baseline and a failed denser-contact case.","",
        "### Recorded repeats","",
        "No recording met all prespecified replay tolerances. Three event",
        "lists differ. The one with identical flags changed early motion",
        "by more than 2 mm. The opposing locked failure became a pass.",
        "These are four new simulated attempts, with the failures retained.",
        "Do not replace original results with the captured repeats.","",
        "| Recorded ID | Source | Gate flags match | Motion Δ mm | Final area Δ points | Passes replay check |",
        "|---|---|---|---:|---:|---|"]
    for c in clips:
        lines.append(f"| {c['id']} | {c['repeat_of']} | {c['same_flags']} | {c['drift_mm']:.3f} | "
                     f"{c['projection_pp']:.3f} | {c['within']} |")
    lines+=["","Each hand trial drops the material from the same nominal start",
        "as its control. Floating-point reductions can change the material",
        "state before first touch. F35 varies only summation order sensitivity",
        "on the four filmed starts. Follow with separate tests of self-contact,",
        "settling and the physical transmission. These trials still use guided",
        "wrists and a 40 g differential inertia per slide. The soft material",
        "and estimated friction are uncalibrated. A designed overfold leaves",
        "mixed piles and arbitrary garment shapes open.","",
        "The CSV retains both corner distances and projected spans, start",
        "and end height and speed, each hand's tracked displacements, forces,",
        "contact measures, initial conditions and run IDs. For a free drop,",
        "the start columns hold the final 2 s state before any grasp. Rows",
        "with integration stops have missing endpoints. See area_history",
        "for free falls and spread_history at 250 ms intervals for hand runs.","",
        *device_report(rows),*sources(g),"","Regenerate with `python -m scripts.spread_report`."]
    (E/"spread.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        style()
        report(groups(INPUTS))
