"""F37g. Matched tests with a 28 mm stem at every appliance and tool start."""
import numpy as np

from robot.machine import AXES,DESIGNS
from robot.storage import Budget
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources
from scripts.extended_hand import candidates
from scripts.loaded_report import entry,TASKS,FACES,MODES
from scripts.stem_report import geometry

NEW="reachtools reachrack reachsink"
INPUTS="loadedhand wetlocal stempilot "+NEW
DELTA=("slip_mm","gap_mm","p05","grip_ratio","spring_N","slider_mm_s","shaft_mm_s","rms_Nm",
       "wrist_Nm","wrist_N","tip_mm","duty_ratio","duration_s","reach_min_mm","wheel_slip_mm",
       "brush_N","late_fast_mm")


def row(r,a):
    c=r["initial"]
    i=c["matched_case"]
    dish=c["task"] in ("load","unload")
    wash=c["task"]=="sink"
    expected="4.1.0" if wash else "3.3.7"
    assert all(expected in z["environment"] for z in (r,a))
    assert a["design"]=="packed" and r["design"]=="packed155"
    if wash:
        assert i==a["initial"]["matched_case"] and a["batch"]=="wetlocal"
    else:
        assert i==a["case"] and a["batch"]=="loadedhand"
    reference=dict(a["initial"],design="packed155",matched_case=i)
    if dish:
        reference.update(guide_sweep=True)
    assert c==reference and r["mode"]==a["mode"]
    x,y=entry(a),entry(r)
    m=r["metrics"]
    d=m.get("guide_sweep",{})
    q=m.get("recontact",{})
    shift=None
    if dish:
        geometry(d)
        assert not y["passed"] or (d["lower_mm"]>=2. and d["uncertainty_um"]<=10.)
    if wash:
        assert min(m["rail_calls"])>0
        for s in (m,a["metrics"]):
            np.testing.assert_allclose(np.abs(s["signed_mm"]),s["final_mm"],atol=1.e-6,rtol=0.)
        shift=float(np.linalg.norm(np.subtract(m["signed_mm"],a["metrics"]["signed_mm"])))
    extra={}
    for k in DELTA:
        extra["delta_"+k]=y[k]-x[k] if None not in (x[k],y[k]) else None
    for j,axis in enumerate(AXES):
        for key in ("effort_peak","speed_peak","duty_axes"):
            extra[axis+"_"+key]=m[key][j]
    return dict(**y,original=a["id"],matched_case=i,solver=expected,prior_pass=x["passed"],
                prior_flags=x["events"],rescued=y["passed"] and not x["passed"],
                lost=x["passed"] and not y["passed"],prior_gap_mm=x["gap_mm"],
                prior_slip_mm=x["slip_mm"],prior_p05=x["p05"],lower_mm=d.get("lower_mm"),
                upper_mm=d.get("upper_mm"),uncertainty_um=d.get("uncertainty_um"),
                closest_s=d.get("closest_s"),samples=d.get("samples"),shift_mm=shift,
                first_ms=q.get("first_ms"),sustained_ms=q.get("clear_ms"),returns=q.get("returns"),
                later_peak_N=q.get("maximum_N"),**extra)


def results(g):
    assert [len(g[k]) for k in INPUTS.split()]==[240,24,36,168,36,24]
    pick=candidates(g)
    twelve=[r for r in g["stempilot"] if r["design"]==pick[r["initial"].get("cutback")]]
    trials=twelve+sum((g[n] for n in NEW.split()),[])
    controls=g["loadedhand"].copy()
    for a in g["wetlocal"]:
        i=a["initial"]["matched_case"]
        assert a["outcome"]=="pass" and controls[i]["initial"]["task"]=="sink"
        controls[i]=a
    ordered=sorted(trials,key=lambda r:r["initial"]["matched_case"])
    assert [r["initial"]["matched_case"] for r in ordered]==list(range(240))
    return [row(r,a) for r,a in zip(ordered,controls,strict=True)]


def plot(g):
    rows=results(g)
    fig,axes=plt.subplots(3,3,figsize=(14.3,10.0))
    fig.subplots_adjust(left=.072,right=.973,top=.853,bottom=.125,hspace=.63,wspace=.32)
    fig.suptitle("What changes when the fingertips reach 4 mm farther?",x=.031,y=.97,ha="left",size=18,weight="bold")
    fig.text(.034,.91,"Within each task, match 155 mm to 151 mm at the same start. Positive values indicate an increase. Crosses mark failed 155 mm paths.")
    for ax,(key,label,unit) in zip(axes.flat,[
        ("gap_mm","Guide clearance at 200 Hz","Change (mm)"),("p05","Measured retention P05","Change in ratio"),
        ("slip_mm","Grip motion","Change (mm)"),("spring_N","Peak spring load","Change (N)"),
        ("slider_mm_s","Slide speed","Change (mm/s)"),("duty_ratio","Duty ratio","Percentage points"),
        ("wrist_Nm","Wrist moment","Change (N m)"),("tip_mm","Tip reserve","Change (mm)"),
        ("duration_s","Cycle duration","Change (s)")],strict=True):
        axis="delta_"+key
        ax.axhline(0.,ls="--",lw=.9,c="#7b8894")
        subset=[t for t in TASKS if any(r[axis] is not None and r["task"]==t for r in rows)]
        for i,task in enumerate(subset):
            for j,face in enumerate(FACES):
                z=[r for r in rows if r["task"]==task and r["face"]==face and r[axis] is not None]
                scale=100. if key=="duty_ratio" else 1.
                x=np.linspace(i-.32+.4*j,i-.08+.4*j,len(z))
                v=np.array([scale*r[axis] for r in z])
                ok=np.array([r["passed"] for r in z])
                ax.scatter(x[ok],v[ok],s=13,color=COLORS[2*j],alpha=.78,lw=0.)
                if not ok.all():
                    ax.scatter(x[~ok],v[~ok],s=48,color=COLORS[1],lw=1.7,marker="x",zorder=3)
        ax.set(ylabel=unit,title=label,xticks=range(len(subset)),xlim=(-.58,len(subset)-.42))
        ax.set_xticklabels(subset,fontsize=8.6,rotation=24 if len(subset)>4 else 0)
        if max(abs(np.array(ax.get_ylim())))<.001:
            ax.set_ylim(-.001,.001)
    fig.text(.034,.061,"Full tip (left)",color=COLORS[0],weight="bold")
    fig.text(.132,.061,"Stepped tip (right)",color=COLORS[2],weight="bold")
    fig.text(.272,.061,"Stick = vacuum. Level and Bevel = swivel mop. All kitchen paths use assists. Reused 12 earlier pilot motions.")
    fig.text(.034,.026,"Native CPU MuJoCo 3.3.7 for tools and rack, 4.1.0 with the local rail change for wash only. Dense transfer gap checks appear separately in the table.")
    save(fig,"reach")


def report(g):
    rows=results(g)
    write_table(E/"reach.csv",rows)
    plot(g)
    racks=[r for r in rows if r["task"] in ("Load","Unload")]
    wash=[r for r in rows if r["task"]=="Sink"]
    assert len(racks)==48 and len(wash)==24
    def val(z,k,fn=max):
        return fn(r[k] for r in z if r[k] is not None)
    def passed(z,key="passed"):
        return f"{sum(r[key] for r in z)}/{len(z)}"
    lines=["# A longer stem trades margin against grip conditions","",
           "![Paired changes from 151 to 155 mm](figures/reach.svg)","",
           "## F37g · 155 mm working reach across tools and plates","",
           "Add 4 mm to each stem and 29.33 g to the whole robot.",
           "Use identical setups and motion targets within each pair.",
           "The 12 pilot unloads at this reach are included once. The",
           "other 228 paths are new. [All matches and differences](reach.csv)",
           "give the original ID for each of the 240 rows. Failures count.",
           "These are reused development starts with two actuator models,",
           "two finger profiles and three observation modes per start.",
           "This sampling cannot estimate success rates in new homes.","",
           "Both reference and instrumented runs include actuator limits.",
           "M uses known state, E adds execution and sensor errors, and",
           "A uses the existing synthetic observation pipeline. The same",
           "device configurations and prepared settings as [F34j](loaded.md)",
           "remain. Floor paths use stands and the return stops. Level",
           "and bevel distinguish swivel mop routes. The counter and",
           "kitchen paths use surveyed stations. The dishwasher uses",
           "handle aids. Sink runs still require two trays and fixed rails.","",
           "| Task | CPU | 151 mm | 155 mm | M | E | A | Recovered | Lost |",
           "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for t in TASKS:
        z=[r for r in rows if r["task"]==t]
        split=" | ".join(passed([r for r in z if r["mode"]==m]) for m in MODES)
        lines.append(f"| {t} | {z[0]['solver']} | {passed(z,'prior_pass')} | {passed(z)} | {split} | "
                     f"{sum(r['rescued'] for r in z)} | {sum(r['lost'] for r in z)} |")
    lines+=["","For washes both hands use 4.1.0 and the local brush",
            "substitution from [F37f](wet.md). Do not pool with 3.3.7.",
            "F34j reported the 200 Hz guide gap. The dense bound is",
            "an extra check on the longer hand. Use the common 200 Hz",
            "observation to interpret the change plotted above.","",
            "### Maxima at 155 mm across each task","",
            "| Task | Slip mm | Spring N | Slide mm/s | Shaft mm/s | Wrist N m | Duty ratio | Min tip mm | Time s |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for t in TASKS:
        z=[r for r in rows if r["task"]==t]
        cells=" | ".join(f"{val(z,k,min if k=='tip_mm' else max):.3f}" for k in (
            "slip_mm","spring_N","slider_mm_s","shaft_mm_s","wrist_Nm","duty_ratio","tip_mm","duration_s"))
        lines.append(f"| {t} | {cells} |")
    lines+=["","Wrist moment is the magnitude at the wrist cut. Duty is the",
            "largest axis RMS divided by its assumed continuous allowance.",
            "An active window in the floor work reaches",
            f"{val(rows,'active_duty'):.3f}. Peak values may occur on different arms and",
            "at different times. Each row below gives the source for the",
            "largest sampled axis effort. Use N and m/s for the lift and",
            "N m and rad/s for rotary axes. These are 200 Hz observations.",
            "Check the unobserved peaks, joint velocity under load and paired",
            "motor sharing before translating a pass to a build decision.","",
            "| Axis | Max effort attempt | Effort | Assumed peak | Speed | Assumed speed | Duty |",
            "|---|---|---:|---:|---:|---:|---:|"]
    arm=DESIGNS["packed155"]
    for i,k in enumerate(AXES):
        extreme=max(rows,key=lambda r:r[k+"_effort_peak"])
        lines.append(f"| {k.title()} | {extreme['id']} | {extreme[k+'_effort_peak']:.4f} | "
                     f"{arm.peak[i]:g} | {val(rows,k+'_speed_peak'):.4f} | {arm.velocity[i]:g} | "
                     f"{val(rows,k+'_duty_axes'):.4f} |")
    lines+=["","### Dishwasher and plate support","",
            "The minimum dense lower bound is over all integration samples",
            "of the plate transfer. The associated upper bound uses two",
            "points on the bodies. Recompute the closest-pose geometry",
            "in the recorded guide frame and retain bracket width in the CSV.",
            f"Over {sum(r['samples'] for r in racks):,} samples the maximum bracket width is",
            f"{val(racks,'uncertainty_um'):.3f} µm. The largest measured guide force is",
            f"{val(racks,'guide_N'):.3f} N. Small positive distances can still fail.",
            "P05 uses measured forces on the two jaws, friction and weight.",
            "The minimum shown is across paths, with a 1.5 lower gate.","",
            "| Task | Hand | Pass | Min gap mm | Min P05 | Worst slip mm | Peak pad N |",
            "|---|---|---:|---:|---:|---:|---:|"]
    for t in ("Load","Unload","Sink"):
        for face in FACES:
            z=[r for r in rows if r["task"]==t and r["face"]==face]
            lower=f"{val(z,'lower_mm',min):.4f}" if t!="Sink" else "—"
            lines.append(f"| {t} | {face} | {passed(z)} | {lower} | {val(z,'p05',min):.3f} | "
                         f"{val(z,'slip_mm'):.2f} | {val(z,'pad_N'):.2f} |")
    lines+=["","### Negative results and controls",""]
    for r in rows:
        if not r["passed"]:
            lines.extend([f"* {r['id']} matched to {r['original']} ({r['mode']}, {r['face']}, {r['motor']})",
                          f"  failed {r['events']} with slip {r['slip_mm']:.3f} mm."])
            if r["lower_mm"] is not None:
                lines.append(f"  Gap is {r['lower_mm']:.4f}–{r['upper_mm']:.4f} mm at the transfer minimum.")
    bad=max(wash,key=lambda r:r["later_peak_N"])
    lines+=["","In the sink the plate center changes by up to",
            f"{val(wash,'shift_mm'):.3f} mm at the end. All 24 release traces include",
            f"new load after first clearing, {val(wash,'returns',min)}–{val(wash,'returns')} returns.",
            f"The maximum later load rises to {bad['later_peak_N']:.3f} N on {bad['id']}.",
            "Time-step agreement remains open. Check the face and spring",
            "through withdrawal on the new reach before changing the drive.","",
            "The longer hand helps many near misses but still leaves the",
            "guide too close on the second unload. Test 159 mm separately",
            "from changing rim height. The [wrist audit](wrist.md) confirmed",
            "that the upper pitch drive clips on both mop routes. The stepped",
            "profile retains a narrow front for cloth and a broad heel.",
            "Test loaded cloth with the same moving mass and both motors.","",
            "Reproduce with `python -m scripts.reach_report`.","",*sources(g)]
    (E/"reach.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        report(groups(INPUTS))
