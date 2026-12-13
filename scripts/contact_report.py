"""F34f–i and F37b, contact depth and direction checks in two CPU engines."""
import numpy as np
from robot.storage import Budget
from robot.ledger import records
from robot.contact_test import UM,ANGLES,MODES
from robot.brush_contact import MODES as RAIL_MODES,RAILS
from scripts.cloth_report import groups,style,E,write_table,COLORS,plt,save

INPUTS="washrelease contactcheck poseclassic posenewer contactstep contactlib brushcheck railclassic raillib"
BATCHES=INPUTS+" contactnew"
PLATE=("poseclassic","posenewer")
BRUSH=("railclassic","raillib")
VERSIONS=("3.3.7","4.1.0")
NAMES=dict(original="Default",tight="1 nm",strict="10 pm",single="Single",legacy="Legacy",polygon="128 sides")
GEOMETRY={"contact_geometry","too_deep","wrong","missing","unreliable","angle","reversed","depth","spurious"}


def pad_error(p):
    return any(p[k] for k in ("too_deep","wrong","missing"))


def brush_error(p):
    return any(p[k] for k in ("angle","reversed","spurious","missing","depth"))


def entry(r):
    m=r["metrics"]
    c=r["initial"]
    pose="poses" in m
    pad=r["batch"] in PLATE
    items=m.get("poses",[])
    fault=pad_error if pad else brush_error
    dist_key="unreliable" if pad else "distance"
    w=m.get("witness",{})
    sep=m.get("separation",{})
    return dict(id=r["id"],batch=r["batch"],case=r["case"],outcome=r["outcome"],events=" ".join(r["events"]),
                backend=r["environment"],mode=r["mode"],source=c.get("source"),
                method=c.get("algorithm",c.get("narrowphase","original")),
                dt_us=c["dt"]*1.e6 if not pose else None,check="pad" if pad else "rail" if pose else "wash",
                held_pairs=len(items) if pose else None,geometric_errors=sum(map(fault,items)) if pose else None,
                distance_errors=sum(p[dist_key] for p in items) if pose else None,
                max_error_um=m.get("max_error_um"),max_over_um=m.get("max_over_um"),
                reversed=m.get("reversed"),max_pose_delta_pm=m.get("max_pose_delta_pm"),
                depth_watch_mm=w.get("max_depth_mm"),depth_violation_mm=w.get("violation_mm"),
                slip_mm=m.get("slip_mm"),pad_peak_N=m.get("support",{}).get("peak_pad_N"),
                shaft_mm_s=sep.get("shaft_mm_s"),slider_mm_s=sep.get("slider_mm_s"),
                brush_peak=max(m.get("brush_peak_N",[]),default=None),placed=m.get("placed"))


def paired(a,b,extras):
    assert a["assets_sha256"]==b["assets_sha256"]
    assert set(a["metrics"])-set(b["metrics"])==set(extras)
    assert {k:v for k,v in a["metrics"].items() if k not in extras}==b["metrics"]


def checks(g):
    assert [len(g[n]) for n in INPUTS.split()]==[12,5,12,12,16,8,1,5,5]
    original=g["contactcheck"][0]
    paired(original,g["washrelease"][2],["witness"])
    paired(g["contactstep"][2],g["contactcheck"][1],["window"])
    brush=g["brushcheck"][0]
    paired(brush,g["contactstep"][5],["brush_event","deepest"])
    assert brush["events"]==g["contactstep"][5]["events"]==["brush_peak"]
    assert len(list(records(batch="contactnew")))==1
    assert all(r["outcome"]=="interrupted" for r in records(batch="contactnew"))
    for r in g["contactlib"]:
        assert "4.1.0" in r["environment"]
    for batch,ver in zip(PLATE,VERSIONS,strict=True):
        for i,r in enumerate(g[batch]):
            c,m=r["initial"],r["metrics"]
            assert ver in r["environment"]
            source=g["contactcheck"][(0,3)[i//6]]
            stored=source["metrics"]["witness"]["worst"]
            assert c["pose"]=={k:stored[k] for k in ("dish_pose","pad_pose","geom","q")}
            assert c["source"]==source["id"]
            assert c["algorithm"]==MODES[i%6]
            assert m["max_pose_delta_pm"]<=1.
            assert [(p["angle_urad"],p["sep_um"]) for p in m["poses"]]==[(a,s) for a in ANGLES for s in UM]
    for batch,ver in zip(BRUSH,VERSIONS,strict=True):
        for i,r in enumerate(g[batch]):
            c,m=r["initial"],r["metrics"]
            assert ver in r["environment"] and c["algorithm"]==RAIL_MODES[i]
            assert c["event"]==brush["metrics"]["brush_event"] and c["source"]==brush["id"]
            assert [(p["angle_urad"],p["shift_um"],p["rail"]) for p in m["poses"]]==[
                (a,s,k) for a in ANGLES for s in UM for k in RAILS]
    flagged=g["railclassic"][1]
    p=flagged["metrics"]["poses"][1]
    assert flagged["metrics"]["matched"] and p["reversed"] and p["rail"]=="rail-1"
    assert p["angle_urad"]==p["shift_um"]==0.
    assert sum(r["metrics"]["reversed"] for n in BRUSH for r in g[n])==1
    assert sum(z["too_deep"] for z in g["poseclassic"][0]["metrics"]["poses"])==3
    assert all(not g[n][i]["events"] for n in PLATE for i in (1,2,7,8))


def plot(g):
    fig,(a,b)=plt.subplots(1,2,figsize=(12.8,6.7),width_ratios=(1.62,.94))
    fig.subplots_adjust(left=.165,right=.97,bottom=.245,top=.788,wspace=.43)
    fig.text(.03,.92,"Contact depth and direction fail independently",fontsize=18,weight="bold")
    fig.text(.03,.852,"Exact stored poses with small shifts and rotations   /   both engines on CPU   /   no controller motion in the static grid")
    names=[]
    table=[]
    for i in (0,6):
        for n,ver in zip(PLATE,VERSIONS,strict=True):
            for j in (0,1,2,3,4,5):
                r=g[n][i+j]
                v=r["metrics"]["poses"]
                table.append([sum(pad_error(p) for p in v if p["sep_um"]==s) for s in sorted(UM)])
                names.append(f"{'Right' if i==0 else 'Left'}    {ver}    {NAMES[r['initial']['algorithm']]}")
    data=np.array(table)
    from matplotlib.colors import ListedColormap
    a.imshow(data,cmap=ListedColormap(["#ecf1f2","#f9bc68","#ea8a43","#d35432","#ab392f","#762b38"]),
             vmin=0.,vmax=5.,aspect="auto")
    for y,x in np.argwhere(data):
        a.text(x,y,str(data[y,x]),ha="center",va="center",color="white" if data[y,x]>2 else "#4a3840",weight="bold",fontsize=8)
    for i in (5.5,11.5,17.5):
        a.axhline(i,color="white",lw=2.8)
    a.set_yticks(np.arange(24),names,fontsize=8)
    a.set_xticks(np.arange(15),[f"{s:g}" for s in sorted(UM)],fontsize=8,rotation=45)
    a.set(title="Pad contact errors per five rotations",xlabel="Shift away from pad (µm)")
    a.tick_params(length=0)
    y=np.arange(len(RAIL_MODES))
    for j,(batch,ver) in enumerate(zip(BRUSH,VERSIONS,strict=True)):
        values=[min(min(a,b) for p in r["metrics"]["poses"] for a,b,_ in p["hits"]) for r in g[batch]]
        b.scatter(values,y+.11*(2*j-1),s=42,color=COLORS[1-j],marker=("o","s")[j],label=ver,zorder=3)
    b.axvline(0.,color="#b9c5cb",lw=.9)
    b.set_yticks(y,[NAMES[k] for k in RAIL_MODES])
    b.set_ylim(4.85,-.7)
    b.set(title="Worst brush normal",xlim=(-1.13,1.14),xlabel="Cosine against reference direction")
    b.annotate("Reversed",(-1.,.89),(-.85,.37),arrowprops=dict(arrowstyle="->",color=COLORS[1]),color=COLORS[1])
    b.legend(frameon=True,edgecolor="#dbe1e4",fontsize=9,loc="center",
             title="MuJoCo",title_fontsize=9,bbox_to_anchor=(.50,.24))
    fig.text(.03,.065,"Pale cells have zero flagged contacts. The static grid tests two saved pad poses and a third brush pose. Distance API errors are tabulated separately.",fontsize=9)
    save(fig,"contact")


def report(g):
    checks(g)
    plot(g)
    write_table(E/"contact.csv",[entry(r) for n in INPUTS.split() for r in g[n]])
    origin=g["contactcheck"][0]
    m=origin["metrics"]
    w=m["witness"]["worst"]
    peak=m["separation"]
    delay=1000*(w["t"]-m["jaw_schedule"]["wash"]["open_s"])
    assert abs(peak["peak"][0]-delay-origin["initial"]["dt"]*1000)<1.e-6
    assert len(g["poseclassic"][0]["metrics"]["poses"][0]["hits_um"])==4
    r=g["brushcheck"][0]
    v=r["metrics"]
    event=v["brush_event"]
    negative=[p for p in event["hits"] if p["rail"]=="rail-1"]
    static=g["railclassic"][1]["metrics"]["poses"][1]
    assert abs(static["api_um"]-static["gap_um"])<1.e-6
    assert len(static["hits"])==3 and all(abs(z+static["gap_um"])<1.e-6 for _,_,z in static["hits"])
    force=sum(p["force_N"] for p,(cosine,_,_) in zip(negative,static["hits"],strict=True) if cosine<0.)
    assert abs(sum(p["force_N"] for p in negative)-event["peak_N"])<2.e-6
    notes=["# When a plate appears to go through the hand","",
        "[All 76 scored runs](contact.csv) · [Protocol](../paper/experiments.md) · [Mechanical context](../design/transmission.md)","",
        "![Contact depth and direction](figures/contact.svg)","",
        "## F34f–g · reconstruct a release spike","",
        "On seed 42000, three of twelve washes with the original 3.3.7",
        "settings exceeded the 40 mm/s slide gate. Each had peak pad",
        "reactions above 26 kN. Case 2 used the 14 mm shoulder and M1.",
        "The extra recorder reproduced the asset and every previous",
        f"measurement. At {w['t']:.4f} s, {delay:.2f} ms after opening,",
        f"the right pad had {w['depth_mm']:.6f} mm reported penetration.",
        f"A translation of {-w['gap_mm']:.6f} mm along the plate normal",
        "suffices to separate those two solids. All four contacts at the",
        "restored pose have the same impossible depth. A numerical failure",
        "invalidates the load estimate. Keep the original failed run.","",
        f"The peak pad load was {m['support']['peak_pad_N']:.2f} N.",
        "In the first step after that contact the slides were moving at",
        f"{peak['peak'][6]:.2f} and {peak['peak'][7]:.2f} mm/s, positive opening.",
        f"The maximum shaft speed over the release was {peak['shaft_mm_s']:.2f} mm/s.",
        "One contact contributed a reported 15,176 N. The forces are",
        "inconsistent with the geometry. Do not size a motor from them.","",
        "### Complete matched trajectories at 0.25 ms","",
        "Depth and excess summarize the contacts deeper than 0.2 mm",
        "observed on the two pads. A zero means none met this filter.",
        "The single-contact run lost the plate. The inscribed polygon",
        "lost the grip margin. Changing contact representation alters",
        "support as well as numerical behavior.","",
        "| Solver | Release slide mm/s | Peak pad N | Slip mm | Depth mm | Excess mm | Events |",
        "|---|---:|---:|---:|---:|---:|---|"]
    for row in g["contactcheck"]:
        e=entry(row)
        notes.append(f"| {NAMES[e['method']]} | {e['slider_mm_s']:.2f} | {e['pad_peak_N']:.2f} | "
                     f"{e['slip_mm']:.2f} | {e['depth_watch_mm']:.6f} | {e['depth_violation_mm']:.6f} | "
                     f"{e['events'] or 'pass'} |")
    notes+=["","## F34h · exact pad and plate poses","",
        "Two starting states were stored in hexadecimal, from original",
        "and legacy failures. Each was restored within the 1 pm and",
        "1e−12 rotation tolerances. Sample five local rotations at 15",
        "axial offsets on each. The following counts combine these two",
        "selected grids per algorithm. Overstated penetration, contact",
        "across a gap and missed certified overlap are checked separately",
        "from the independent signed-distance API. Small errors or",
        "unresolved directions can pass these one-sided checks.","",
        "| CPU version | Method | Poses | Contact errors | Distance API errors | Worst excess µm |",
        "|---|---|---:|---:|---:|---:|"]
    for ver,name in zip(VERSIONS,PLATE,strict=True):
        for i,mode in enumerate(MODES):
            s=[entry(r) for r in g[name][i::len(MODES)]]
            notes.append(f"| {ver} | {NAMES[mode]} | {sum(x['held_pairs'] for x in s)} | "
                         f"{sum(x['geometric_errors'] for x in s)} | {sum(x['distance_errors'] for x in s)} | "
                         f"{max(x['max_over_um'] for x in s):.4f} |")
    notes+=["","Default and single-contact 3.3.7 both failed at the right",
        "pad's zero angle and −0.01, 0 and +0.01 µm shifts. The left",
        "pad had 14 contact errors with legacy in both versions.",
        "At 1 nm and 10 pm, 100 iterations, neither engine flagged",
        "a pad pose. This narrowly scoped result does not generalize",
        "to brushes or to all motions.","",
        "## F34i · motion is still sensitive","",
        "The 1 nm repeat of contactcheck 1 reproduced all prior metrics.",
        "Three of twelve 1 nm washes in 3.3.7 failed brush peak gates.",
        "Two of four 10 pm trials exceeded 10 mm slip. At 0.25 ms the",
        "four default and four 1 nm 4.1.0 native CPU trials passed the task",
        "gates. The interrupted 4.1.0 reset remains under contactnew.",
        "Contactlib preserves every original input. Gate counts alone",
        "cannot establish step convergence. F34k checks the displacement",
        "between signed tray positions and intermediate motion.","",
        "## F37b · a reversed brush contact","",
        f"Contactstep 5 and its exact replay {r['id']} report",
        f"{event['peak_N']:.6f} N at {event['t']:.3f} s on the negative rail.",
        f"Time over 15 N was {v['brush_hot_ms'][1]:.3f} ms, a single step,",
        f"with {v['brush_over_Ns'][1]*1000:.3f} mN s excess impulse.",
        f"The same rail peaked at {v['brush_sampled_N'][1]:.3f} N on the",
        f"200 Hz monitor. The largest rolling 5 ms average was {v['brush_window_N'][1]:.3f} N.",
        "These observation rates explain why an apparently gentle contact",
        "can still exceed the gate. Neither replaces the raw signal.","",
        "The analytic reference finds the distance from the capsule's",
        "centerline segment to the finite solid cylinder. The squared",
        "distance to a convex body along a line is convex. Bracket a",
        "minimum by its derivative using the projection onto the cylinder.",
        "The segment and solid are disjoint in all poses. Expanding the",
        "segment by its radius subtracts that radius from the signed",
        "separation. The nearest pair supplies the ideal contact normal.",
        "The second check compares each direction against the capsule",
        "radius through the reported point. Both account for contact order.","",
        f"The independent penetration is {-static['gap_um']:.6f} µm.",
        "All three reported depths agree to six decimals in µm, yet the",
        f"middle contact points backwards, cosine {static['hits'][1][0]:.6f}.",
        f"It carried {force:.6f} N in the dynamic run. The original",
        "positions give the exact same normals at rest to the saved",
        "precision. A force cannot be subtracted after the coupled solve.",
        "Retain the failure and reject this particular load measurement.","",
        "| CPU version | Method | Rail and pose pairs | Bad directions | Depth or existence errors | Distance API errors |",
        "|---|---|---:|---:|---:|---:|"]
    for ver,name in zip(VERSIONS,BRUSH,strict=True):
        for r in g[name]:
            m=r["metrics"]
            bad=sum(p["missing"] or p["depth"] or p["spurious"] for p in m["poses"])
            notes.append(f"| {ver} | {NAMES[r['initial']['algorithm']]} | {m['samples']} | "
                         f"{m['angle']} | {bad} | {m['distance']} |")
    notes+=["","The 4.1.0 CPU library cleared both local contact grids with",
        "its native default and 1 nm settings. The legacy distance API",
        "failed every brush pair even when the contacts passed. These",
        "experiments isolate a local numerical problem. New force estimates",
        "still require temporal and material validation. Continue logging",
        "contact direction at every step during wet motion. Keep different",
        "CPU libraries and their Python environments separate.","",
        "## Source attempts","",
        "| Batch | Records | Scored | Passed | Geometry or API flags | Interrupted |",
        "|---|---|---:|---:|---:|---:|"]
    for name in BATCHES.split():
        rows=g.get(name,[])
        interrupted=sum(r["outcome"]=="interrupted" for r in records(batch=name))
        links=" · ".join(f"[{i+1}](runs/{p.name})" for i,p in enumerate(sorted((E/"runs").glob(name+".*.jsonl"))))
        notes.append(f"| [{name}](configs/{name}.json) | {links} | {len(rows)} | "
                     f"{sum(not r['events'] for r in rows)} | "
                     f"{sum(bool(GEOMETRY.intersection(r['events'])) or bool(r['metrics'].get('distance')) for r in rows)} | {interrupted} |")
    notes+=["","Regenerate with `python -m scripts.contact_report`. All simulations",
            "used the native CPU engine, including the 4.1.0 comparison in",
            "the accelerated environment. The two static grids contain 1,800",
            "pad poses and 1,500 rail and pose pairs. Each run record holds",
            "the complete signed readings, including the nonqualifying cases."]
    (E/"contact.md").write_text("\n".join(notes)+"\n")


if __name__=="__main__":
    with Budget().reserve(14_000_000):
        style()
        report(groups(INPUTS))
