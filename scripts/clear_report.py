"""F40a. Compare the same household start across mechanism, control and synthetic sensing."""
from collections import Counter,defaultdict
import numpy as np

from scripts import profile_report as profile, plate_guard
from scripts.cloth_report import E,groups,style,save,write_table,sources,COLORS,plt
from scripts.drive_sample import low,high,count
from robot.storage import Budget

INPUTS=profile.INPUTS+" widerack plateguard"
LEVELS=("estimate",*plate_guard.BUILD)
LABELS=("Prior","Assembly","Housing","Allowance")
TABLES=("plateguard","platemodes","platefails")


def mechanical(index,mode):
    return index-{"M":0,"E":4,"A":8}[mode]


def compare(a,b):
    """Corresponding physical state, independently sampled observations."""
    diff={k for k in a.keys()|b.keys() if a.get(k)!=b.get(k)}
    assert not diff-{"origin_case","mode","matched_case","wrist_case","size_trace"},diff
    assert a["mode"]=="M" and mechanical(b["matched_case"],b["mode"])==a["matched_case"]
    assert a["origin_case"]+{"M":0,"E":100,"A":200}[b["mode"]]==b["origin_case"]


def results(g,prior=None):
    assert [r["initial"] for r in g["plateguard"]]==list(plate_guard.cases())
    selected=profile.paired(g["widerack"]+g["plateguard"],LEVELS)
    if prior is None:
        prior=profile.results(g)
    raw={r["id"]:r for k in INPUTS.split() for r in g[k]}
    table={}
    faults=[]
    for q in prior+selected:
        if q["level"] not in LEVELS:
            continue
        r=raw[q["id"]]
        c,m=r["initial"],r["metrics"]
        key=mechanical(q["index"],q["mode"]),q["khz"],q["level"]
        start=table.setdefault(key,{})
        assert q["mode"] not in start
        start[q["mode"]]=q
        first=min(r["events"],key=lambda x:r["event_s"][x],default=None)
        assert bool(first)!=q["band"] and q["retries"]==q["interventions"]==0
        real=m["guide_sweep"]
        if q["mode"]=="M":
            continue
        spring=m["jaw_drive"]["b"]
        closing=m["jaw_schedule"]["doorclose"]
        assert closing["close_s"]<spring["force_at_s"]<closing["move_s"]
        assert spring["peak_N"]==q["spring_N"]
        assert q["uncertainty_um"]<=10. and q["guide_N"]==q["guide_ms"]==0.
        item=m.get("checks",{}).get("rackout",{})
        preceding=raw[q["preceding"]]["metrics"]
        frame=item.get("frame_sha256")
        q.update(base_index=key[0],first_flag=first,first_record_s=r["event_s"].get(first),
                 peak_at_s=spring["force_at_s"],over_ms=spring["over_ms"],
                 handle_close_s=closing["close_s"],handle_move_s=closing["move_s"],
                 gap_miss=q["lower_mm"]<2.,spring_miss=q["spring_N"]>36.,
                 radius_mm=m["reference_radius"]*1000,center_mm=m["center_error_mm"],
                 adjust_x_mm=m["correction_mm"][0],adjust_y_mm=m["correction_mm"][1],
                 from_previous_x_mm=m["correction_mm"][0]-preceding["correction_mm"][0],
                 from_previous_y_mm=m["correction_mm"][1]-preceding["correction_mm"][1],
                 depth_points=item.get("item",{}).get("points"),depth_sha256=frame,
                 housing_x_mm=real["box_mm"][0],housing_z_mm=real["box_mm"][2])
        assert (frame is not None)==(q["mode"]=="A")
        assert q["gap_miss"]==("gap_margin" in r["events"])==("guide_clearance" in r["events"])
        assert q["spring_miss"]==("spring_force" in r["events"])
        if first:
            faults.append(dict(id=q["id"],index=q["index"],mode=q["mode"],level=q["level"],
                       motor=q["motor"],khz=q["khz"],first=first,flag_s=q["first_record_s"],
                       guide_s=r["event_s"].get("guide_clearance"),sweep_s=r["event_s"].get("gap_margin"),
                       spring_record_s=r["event_s"].get("spring_force"),closest_s=q["nearest_s"],
                       peak_at_s=q["peak_at_s"],over_ms=q["over_ms"],handle_close_s=q["handle_close_s"],
                       lower_mm=q["lower_mm"],upper_mm=q["upper_mm"],spring_N=q["spring_N"],
                       slip_mm=q["slip_mm"],paired_id=q["other"]))
    rows=[]
    for (start,rate,level),modes in sorted(table.items()):
        mech,track,depth=(modes[k] for k in "MEA")
        d=dict(base_index=start,khz=rate,level=level,task=mech["task"],
               diameter_mm=mech["diameter_mm"],motor=mech["motor"])
        a=raw[mech["id"]]["initial"]
        assert set(modes)==set("MEA") and mech["paired"]
        for mode,q in modes.items():
            compare(a,raw[q["id"]]["initial"])
            for k in ("id","events","lower_mm","slip_mm","spring_N","paired"):
                d[mode+"_"+k]=q[k]
        for k in ("lower_mm","slip_mm","spring_N"):
            d["tracking_"+k]=track[k]-mech[k]
            d["sensing_"+k]=depth[k]-track[k]
        rows.append(d)
    assert len(selected)==128 and len(rows)==64
    return selected,rows,faults


def plot(data):
    rows,cross,_=data
    fig,(a,b)=plt.subplots(1,2,figsize=(12.8,5.95),gridspec_kw={"width_ratios":[1.35,1.]})
    fig.subplots_adjust(left=.063,right=.978,top=.775,bottom=.237,wspace=.21)
    fig.text(.023,.923,"The plate clears the housing but can lose the 2 mm margin",size=16,weight="bold")
    fig.text(.023,.854,"Assisted rack unloading     /     64 mm end     /     220 and 240 mm plates     /     same starts at 4 and 8 kHz",size=10,color="#415966")
    labels=("Reference","Tracking","Synthetic depth")
    for col,mode in enumerate("MEA"):
        for j in range(8):
            dia=220+20*(j//4)
            motor=("M1","M6")[(j//2)%2]
            level=("guard","margin")[j%2]
            subset=sorted((x for x in cross if x["task"]=="Unload" and x["level"]==level and
                    x["motor"]==motor and x["diameter_mm"]==dia),key=lambda x:x["khz"])
            assert len(subset)==2
            y=[x[mode+"_lower_mm"] for x in subset]
            x=j+(col-1)*.195
            a.plot([x,x],y,color=COLORS[col],lw=1.5)
            a.scatter([x],[y[0]],s=32,c=COLORS[col],zorder=4,label=labels[col] if j==0 else None)
            a.scatter([x],[y[1]],s=18,facecolor="white",edgecolor=COLORS[col],lw=1.1,zorder=5)
    a.axhspan(0.,2.,color="#f8ece6")
    a.axhline(2.,c="#835241",lw=.95,ls="--")
    a.legend(loc="upper center",ncol=3,fontsize=8.4,frameon=False)
    a.set(xticks=np.arange(8),xticklabels=["H","H+"]*4,ylim=(0.,11.4),xlim=(-.55,7.55),
          ylabel="Lower bound on closest distance (mm)")
    for j,label in enumerate(("220 • M1","220 • M6","240 • M1","240 • M6")):
        a.text(j*2+.5,-.124,label,ha="center",transform=a.get_xaxis_transform(),fontsize=8.5)
        if j<3:
            a.axvline(1.5+2*j,lw=.6,c="#ced9db")
    b.axhspan(36.,36.08,color="#f8ece6")
    b.axhline(36.,c="#835241",lw=.95,ls="--")
    for j,mode in enumerate("EA"):
        sub=[x for x in rows if x["mode"]==mode and x["task"]=="Unload" and x["motor"]=="M1" and x["diameter_mm"]==240]
        for rate in (4,8):
            y=[next(q["spring_N"] for q in sub if q["khz"]==rate and q["level"]==key) for key in LEVELS]
            b.plot(np.arange(4)+(j-.5)*.15,y,c=COLORS[j+1],marker="o",lw=1.2,ms=5 if rate==4 else 4,
                   ls="-" if rate==4 else ":",mfc="white" if rate==8 else COLORS[j+1])
    b.set(xticks=range(4),xticklabels=LABELS,ylabel="Peak spring force (N)",ylim=(35.82,36.063),xlim=(-.34,3.34))
    b.text(.03,.84,"36 N limit",color="#835241",fontsize=8.8,transform=b.transAxes)
    b.text(.025,.043,"240 mm plate   /   M1   /   force axis enlarged",fontsize=8.6,color="#405e6f",transform=b.transAxes)
    fig.text(.025,.074,"Filled dots at 4 kHz, open dots at 8 kHz. Lines at left join the two rates. H includes the housing, H+ adds the mass allowance.",size=9,color="#405666")
    fig.text(.025,.033,"M1 and M6 denote two jaw drives. All measurements come from simulation. No unassisted rack access or physical contact margin has been established.",size=8.8,color="#405666")
    save(fig,"plateguard")

def report(g,data):
    samples,pairs,failed=data
    counts=Counter(q["first"] for q in failed)
    forces=[q for q in samples if q["spring_miss"]]
    gaps=[q for q in samples if q["gap_miss"]]
    assert counts=={"guide_clearance":13,"spring_force":2} and len(gaps)==13 and len(forces)==4
    assert all(q["housing_x_mm"]==17.1 and q["housing_z_mm"]==-26. for q in gaps)
    assert all(q["task"]=="Unload" and q["mode"]!="M" for q in samples if not q["band"])
    assert all(q["index"] in (150,154) and q["level"]=="margin" for q in forces)
    assert all(q["upper_mm"]<2. and q["lower_mm"]>0. for q in gaps)
    assert all(abs(q["fast_minus_slow_slip_mm"])<1. for q in samples)
    affected=[q for q in samples if q["level"]=="guard" and q["mode"]=="A" and
              (q["from_previous_x_mm"] or q["from_previous_y_mm"])]
    assert len(affected)==9
    text=["# F40a · two different failures during one unloading cycle","",
          "![Matched clearance and force](figures/plateguard.svg)","",
          "**97 of 112 new transfers pass.** Add 16 previously frozen",
          "4 kHz controls to obtain 113 of 128. Thirteen lose the",
          "2 mm distance margin between plate and enclosure. Four",
          "exceed 36 N while gripping the dishwasher door after",
          "placing the plate. Two runs have both problems. Keep the",
          "full cycle rejected and test the two mechanisms separately.","",
          "## A wider enclosure costs clearance","",
          "Start at a closed dishwasher with a manual sleeve, one",
          "upright disc and V supports. There are two plate sizes",
          "(220 and 240 mm), two drive choices, two directions and",
          "two clocks. Prior retains the earlier mass estimate. Assembly",
          "uses the CAD mass and inertia. Housing adds the larger",
          "collision envelope. Allowance adds unknown mass provisions.",
          "See [the mass profiles](loadprofile.md). All models were",
          "rebuilt, with matching XML digests. The control readings",
          "include every original event, no retries and no interventions.","",
          "| Input | Build | Pass | Pairs | Minimum gap (mm) | Peak load (N) |",
          "|---|---|---:|---:|---:|---:|"]
    for name,mode in (("Tracking","E"),("Depth","A")):
        for k,label in zip(LEVELS,LABELS,strict=True):
            sub=[q for q in samples if q["level"]==k and q["mode"]==mode]
            text.append(f"| {name} | {label} | {count(sub,'band')}/16 | {count(sub,'paired')//2}/8 | "
                        f"{low(sub,'lower_mm'):.4f} | {high(sub,'spring_N'):.4f} |")
    text+=["","Both rates must pass, with at most 1 mm drift disagreement.",
          f"Maximum drift is {high(samples,'slip_mm'):.3f} mm of 8. The largest clock",
          f"difference is {max(abs(x['fast_minus_slow_slip_mm']) for x in samples):.3f} mm. "
          f"Shaft and slide peak at {high(samples,'shaft_mm_s'):.2f} and",
          f"{high(samples,'slider_mm_s'):.2f} mm/s of 40. Stored wrist torque reaches",
          f"{high(samples,'wrist_Nm'):.3f} N m. The limiting events are elsewhere.","",
          "## Same hardware and household start, different inputs","",
          "Compare both builds with housing, restricting to unload.",
          "Match the physical configuration and seed exactly across",
          "[M](loadprofile.md), E and A, allowing the mode, its indices",
          "and the depth diagnostic to differ.","",
          "| Unload | Both clocks pass | Least gap (mm) |","|---|---:|---:|"]
    source=[p for p in pairs if p["task"]=="Unload" and p["level"] in ("guard","margin")]
    for k,label in zip("MEA",("M · reference","E · tracking","A · synthetic depth"),strict=True):
        text.append(f"| {label} | {count(source,k+'_paired')//2}/8 | {low(source,k+'_lower_mm'):.4f} |")
    text+=["","All eight corresponding load pairs pass for each mode.",
          "E updates the plate pose from the simulated state at rack",
          "withdrawal. Its center error at this update is zero, yet",
          "some carries fail. For E 139 with housing, X adjustment",
          "changes from −8.735 to −1.331 mm as integration changes",
          "from 4 to 8 kHz. The minimum distance changes from",
          "5.804 to 1.339 mm. The rack motion can change the state",
          "presented to the gripper. Drift agreement cannot establish",
          "clock convergence of the complete transfer.","",
          "In A the plate estimate comes from simulated depth.",
          "Adding the housing to assembly changes at least one",
          "center correction component in nine of 16 A rows.",
          "A 154 at 4 kHz with housing has a 3.863 mm center error",
          "and 0.816 mm gap. E 150 at the same start leaves 1.816 mm.",
          "Do not assign the entire A change to the mechanical envelope",
          "or isolate a sensor cause from this comparison alone.","",
          "## The first flag and the later peak","",
          f"All {len(gaps)} gap misses are near the front lower edge at X = 121.4,",
          f"Z = −26 mm, {low(gaps,'nearest_s'):.3f} to {high(gaps,'nearest_s'):.3f} s from start. The minimum",
          f"lower bound is {low(gaps,'lower_mm'):.4f} mm. Even the largest upper bound of",
          f"the misses is {high(gaps,'upper_mm'):.4f} mm. All are positive distances and all",
          "miss the modeling requirement. No recorded guide load.",
          "The lower and upper bounds bracket sampled configurations",
          "to 10 µm, with no interpolation guarantee between steps.",
          "Try a two-height cover on the complete recorded poses.",
          "A 1 mm trim cannot recover even 2 mm at the worst pose.","",
          "In all 128 trials the maximum spring load occurs between",
          "finger closure and start of door motion on the final handle",
          "grasp. M1 at 240 mm with added mass exceeds 36 N on E 150",
          "and A 154 at both rates. The spring flag is recorded at",
          "cycle completion. Use the separately recorded peak time.","",
          "| Input | Clock (kHz) | Peak (N) | Peak time (s) | Above 36 N (ms) |",
          "|---|---:|---:|---:|---:|"]
    for x in forces:
        text.append(f"| {x['mode']} {x['index']} | {x['khz']} | {x['spring_N']:.4f} | "
                    f"{x['peak_at_s']:.4f} | {x['over_ms']:.3f} |")
    text+=["","Lower the cap only on the closing handle grip. Keep",
          "the plate force, release timing, drive and thresholds",
          "fixed. Repeat with a fitted pin cartridge. Neither change",
          "addresses the size of the enclosure.","",
          "## Reproduction","",
          "Run `python -m scripts.clear_report`. Inspect [128 observations](plateguard.csv),",
          "[64 matched modes](platemodes.csv) and [15 failed cycles](platefails.csv).",
          "The earlier M results are retained separately. Attempts",
          "interrupted before completion are identified in the ledger.","",
          *sources({k:g[k] for k in ("widerack","plateguard")})]
    return "\n".join(text)+"\n"


if __name__=="__main__":
    with Budget().reserve(25_000_000):
        data=groups(INPUTS)
        values=results(data)
        for key,rows in zip(TABLES,values,strict=True):
            write_table(E/(key+".csv"),rows)
        (E/"plateguard.md").write_text(report(data,values))
        style()
        plot(values)
