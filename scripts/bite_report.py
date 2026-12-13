"""F36b,c. Evaluate grip retention with a motor, staged spring and equalized slides."""
import numpy as np

from robot.storage import Budget
from scripts.cloth_report import groups,perf,write_table,style,E,save,plt,COLORS,sources,device_report

INPUTS="rackpick rackdelay"
ACTUATORS=("Direct","M1","M6")
DELAYS=("Original","Dwell","Slow")
TIMES=((0.,0.,0.),(0.,1.4,.65),(1.4,0.,.65))


def entry(r,source,design="packed"):
    c=r["initial"]
    m=r["metrics"]
    drive=c.get("series")
    plant=drive["plant"].upper() if drive else "Direct"
    j=(m["jaw_drive"][0] if drive else {})
    delay=c.get("pinch_timing")
    at=m.get("at_lift",{})
    pre=at.get("mean_contact_N",(None,None))
    k=TIMES.index(tuple(delay[q] for q in ("gather","pause","opening"))) if delay else 0
    assert c["accumulation"]=="fixed" and c["speed_gate"] and c["design"]==design
    if delay:
        assert c["observe_gather"] and abs(at["time_s"]-1.87-sum(TIMES[k][:2]))<1.e-6
        assert {key:v for key,v in c.items() if key not in
            ("pinch_timing","observe_gather","duration","matched_case")}==source["initial"]
        assert source["assets_sha256"]==r["assets_sha256"]
        if k==0:
            assert {key:v for key,v in m.items() if key!="at_lift"}==source["metrics"]
            assert source["events"]==r["events"]
    assert m["curve"][8][0]==1.61 and (m["slide_mm"] is None)==(m["patch_size"]==0)
    assert (r["outcome"]=="pass")== (not r["events"])
    speed=1000.*m["jaw_m_s"]
    return dict(id=r["id"],reference=source["id"],case=source["case"],batch=r["batch"],
        layers=c["layers"],site="Edge" if c["center"][0]<0. else "Center",
        face="Step" if c["gripper"]=="stepped" else "Full",opening_mm=round(1000*c["opening"]),
        motor=plant,timing=DELAYS[k],duration_s=c.get("duration",5.6),events=" ".join(r["events"]),
        passed=not r["events"],individual_ok=speed<=40.,
        strict_pass=not r["events"] and speed<=40.,
        hold_min_mm=m["hold_min_mm"],raised_pct=100*m["mass_fraction"],
        held_pct=100*m["held_fraction"],slide_mm=m["slide_mm"],patch_size=m["patch_size"],
        early_gap_mm=m["curve"][8][2],early_ridge_mm=m["curve"][8][1],lift_s=at.get("time_s"),
        lift_gap_mm=at.get("gap_mm"),lift_ridge_mm=at.get("ridge_mm"),lift_pad_mm=at.get("underside_mm"),
        both_pre_pct=100*at["both_fraction"] if at else None,pre_left_N=pre[0],pre_right_N=pre[1],
        peak_both_N=m["peak_both_N"],force_N=m["peak_jaw_N"],down_N=m["peak_down_N"],
        release_mm=m["release_mm"],end_speed95_m_s=m["end_speed95_m_s"],
        spring_N=j.get("peak_N"),deflection_mm=j.get("deflection_mm"),float_mm=j.get("float_mm"),
        shaft_mm_s=j.get("speed_mm_s"),slider_mm_s=j.get("slider_mm_s"),limiter_ms=j.get("limited_ms"),
        speed_mm_s=speed,differential_mm_s=m["peak_pair_mm_s"][0],
        peak_Nm=j.get("peak_Nm"),rms_Nm=j.get("rms_Nm"),curve_fraction=j.get("curve"),
        lower_touch_N=m["lower_contact"] if c["layers"]==2 else None,lower_dwell_N=m.get("lower_dwell_N"),
        lower_rise_mm=m["lower_mm"][0] if c["layers"]==2 else None,
        lower_drift_mm=m["lower_mm"][1] if c["layers"]==2 else None,
        upper_clearance_mm=m.get("upper_clearance_mm"),upper_touch=m.get("upper_touch"),
        hold_left_N=m["interface"]["hold_normal_N"][0],hold_right_N=m["interface"]["hold_normal_N"][1],
        vf_indent_mm=m["vf_indent_mm"],ee_indent_mm=m["ee_indent_mm"],
        pressure_kPa=m["pressure_kPa"],strain=m["strain"],fingers_mm=m["fingers_mm"],
        **perf(r))


def results(g):
    main=g["rackpick"]
    later=g["rackdelay"]
    assert len(main)==48 and len(later)==24
    rows=[entry(r,r) for r in main]
    slow=[entry(r,main[r["initial"]["matched_case"]]) for r in later]
    assert len({(r["layers"],r["site"],r["opening_mm"],r["face"],r["motor"]) for r in rows})==48
    assert {r["motor"] for r in rows}==set(ACTUATORS)
    assert {(r["case"],r["timing"]) for r in slow}=={
        (r["case"],k) for r in rows if r["motor"]=="M1" and r["opening_mm"]==36 for k in DELAYS}
    return rows+slow


def groups_of(rows,fields):
    by={}
    for r in rows:
        by.setdefault(tuple(r[k] for k in fields),[]).append(r)
    return list(by.items())


def plot(g):
    rows=results(g)
    fig,axes=plt.subplots(2,3,figsize=(14.6,8.6))
    fig.subplots_adjust(top=.813,left=.065,right=.966,wspace=.29,hspace=.54,bottom=.17)
    fig.suptitle("A closed jaw can still lose the ridge",x=.034,y=.965,ha="left",size=19,weight="bold")
    fig.text(.035,.894,"Free 240 × 180 mm pieces   /   48 kHz simulation   /   Hollow markers fail original checks. A red ring adds the individual finger limit.")
    for j,(lab,col,mk) in enumerate(zip(ACTUATORS,COLORS[:3],"os^",strict=True)):
        axes[0,0].scatter([],[],color=col,marker=mk,label=lab)
    for j,(lab,col,mk) in enumerate(zip(DELAYS,COLORS[2:5],"os^",strict=True)):
        axes[1,0].scatter([],[],color=col,marker=mk,label=lab)
    for k,(part,xvars,styles,values,legend) in enumerate((
        (rows[:48],["layers","site","opening_mm","face"],ACTUATORS,
            (("hold_min_mm","Minimum held height","mm",40.),("slide_mm","Patch drift","mm",12.),
             ("differential_mm_s","Peak half-gap rate","mm/s",40.)),0),
        (rows[48:],["layers","site","face"],DELAYS,
            (("lift_gap_mm","Gap at lift","mm",None),("lift_ridge_mm","Ridge at lift","mm",None),
             ("hold_min_mm","Minimum held height","mm",40.)),2))):
        data=groups_of(part,xvars)
        for ax,(key,title,unit,gate) in zip(axes[k],values,strict=True):
            low=key=="slide_mm"
            for i,(x,b) in enumerate(data):
                ax.axvspan(i-.5,i+.5,fc="#eff3f6" if (i//(4 if not k else 2))%2 else "#fff",lw=0,zorder=0)
                ys=[]
                for r in b:
                    j=styles.index(r["timing" if k else "motor"])
                    y=r[key]
                    col=COLORS[legend+j]
                    sym="os^"[j]
                    x0=i+(j-1)*.24
                    if y is None:
                        assert low
                        ax.plot(x0,-7.,marker="x",ms=4,c=col,zorder=3)
                    else:
                        ax.plot(x0,y,marker=sym,ms=4.6 if not k else 6.,mec=col,
                                mfc=col if r["passed"] else "white",zorder=3)
                        if r["passed"] and not r["strict_pass"]:
                            ax.plot(x0,y,marker="o",ms=8.5,mec=COLORS[1],mfc="none",zorder=4)
                        ys.append((x0,y))
                    if key=="differential_mm_s" and r["shaft_mm_s"] is not None:
                        ax.plot(x0,r["shaft_mm_s"],"_",c=col,ms=5,zorder=2)
                if len(ys)>1:
                    ax.plot(*zip(*sorted(ys)),lw=.75,c="#a2aeba")
            labels=[str(x[2])+("S" if x[-1]=="Step" else "F") if k==0 else
                    ("S" if x[-1]=="Step" else "F") for x,_ in data]
            ax.set(title=title,ylabel=unit,xlim=(-.5,len(data)-.5),xticks=range(len(labels)),xticklabels=labels)
            ax.tick_params(axis="x",labelsize=7.5 if k==0 else 9.)
            for group,title2 in enumerate(("1 edge","1 center","2 edge","2 center")):
                ax.text((group+.5)/4,-.19,title2,ha="center",transform=ax.transAxes,fontsize=9.)
            if gate:
                ax.axhline(gate,lw=1,c="#565e65",ls="--")
            if low:
                ax.set_ylim(-10,80)
            if key=="hold_min_mm":
                ax.set_ylim(-6,97)
        axes[k,0].legend(ncol=3,loc="upper center",bbox_to_anchor=(.5,1.33),frameon=False,fontsize=9.)
    fig.text(.035,.069,"Top row compares drives at both openings (mm). F = full pad, S = stepped pad. Crosses indicate no patch. Short bars give the shaft rate.",fontsize=9.5)
    fig.text(.035,.031,"Bottom row compares closure timing on M1 at 36 mm. The same opening and lift targets were used in all three cases. Shading separates sites.",fontsize=9.5)
    save(fig,"bite")


def report(g):
    rows=results(g)
    front,later=rows[:48],rows[48:]
    write_table(E/"bite.csv",rows)
    plot(g)
    singles=[r for r in front if r["motor"]!="Direct"]
    step=[r for r in singles if r["face"]=="Step" and r["site"]=="Center"]
    assert len(step)==8 and all(r["strict_pass"] for r in step)
    direct=front[3]
    assert direct["passed"] and not direct["strict_pass"]
    assert sum(r["passed"] for r in singles if r["site"]=="Edge")==0
    lines=["# Where to land a flat pinch","",
           "![Effect of actuation and timing on pickup](figures/bite.svg)","",
           "## F36b · actuated pinches on an intact surface","",
           "At the center, the stepped fingers held in all eight tests",
           "with a sampled motor, the full-width version in three.",
           "One millimeter inside the edge, the same drives missed all",
           "sixteen. A second piece underneath helped the full width",
           "form a ridge in these synthetic starts. Isolate substrate",
           "friction and overhang before assuming the same on real cloth.","",
           "[All 72 paths](bite.csv) include every gate, pre-lift readings",
           "where available, angular effort, separation and GPU timing.",
           "Each piece is 240 × 180 mm, 13.16 g, 10 mm mesh pitch, free",
           "on a continuous plane. The second piece begins directly under",
           "the first. The wrist follows a guided approach and lift.",
           "Contact alone carries the fabric. Use the coarse solution for",
           "development until the mesh, time step and material checks agree.","",
           "Each entry counts the two openings, 36 and 22 mm, under the",
           "original gates. F marks full width, S the 14 mm shoulder with",
           "44 mm forward span and a 104 mm heel. Direct is the former",
           "independent-slide comparator with 40 g reflected into opening.",
           "M1 and M6 use 109 g slides, a 120 g carrier, transverse float,",
           "a common rack and the sampled spring drive. Several mechanical",
           "features change together. Only M1 versus M6 isolates the plant.","",
           "| Pieces | Site | Pad | Direct | M1 | M6 | Worst half-gap rate mm/s | Worst effort N |",
           "|---:|---|---|---:|---:|---:|---:|---:|"]
    for (layers,site,face),z in groups_of(front,["layers","site","face"]):
        counts=" | ".join(f"{sum(r['passed'] for r in z if r['motor']==p)}/2" for p in ACTUATORS)
        lines.append(f"| {layers} | {site} | {face} | {counts} | "
                     f"{max(r['differential_mm_s'] for r in z):.2f} | {max(r['force_N'] for r in z):.2f} |")
    lines+=["","### Audit of speed and acquisition","",
            "The historical half-gap and motor tests admit 17/48.",
            "A second check caps either finger along the grasp axis at",
            "40 mm/s, including shared translation. This admits 16/48.",
            f"Direct case 3 moved one pad at {direct['speed_mm_s']:.2f} mm/s",
            f"while changing the half-gap at {direct['differential_mm_s']:.2f} mm/s.",
            "Exclude this edge pick from hardware comparisons. Direct case",
            "15 retained the piece but failed the original speed check.",
            "For a floating guide, an individual finger rate includes carrier",
            "motion. Treat it separately from speed in the transmission.","",
            "The dwell requires ≥90% bilateral load at 0.05 N, ≥40 mm",
            "peak height throughout and ≥5% of the mass up by 25 mm.",
            "The tracked patch must exist and drift at most 12 mm.",
            "An absent patch has no drift value. A 40 mm final clearance,",
            "unloaded retreat and settling are also required. Passing",
            "these conditions only establishes a partial lift of the piece.","",
            "| Case | Motor | Pieces | Start mm | Held mm | Mass up % | Drift mm | Lower rise / drift mm | Mean load L / R N | Shaft mm/s |",
            "|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for r in step:
        under=f"{r['lower_rise_mm']:.2f} / {r['lower_drift_mm']:.3f}" if r["layers"]==2 else "—"
        lines.append(f"| {r['case']} | {r['motor']} | {r['layers']} | {r['opening_mm']} | "
                     f"{r['hold_min_mm']:.2f} | {r['raised_pct']:.1f} | {r['slide_mm']:.3f} | {under} | "
                     f"{r['hold_left_N']:.2f} / {r['hold_right_N']:.2f} | {r['shaft_mm_s']:.2f} |")
    lower=[r for r in singles if r["passed"] and r["layers"]==2]
    lines+=["",f"In the {len(lower)} motorized double-layer passes the largest",
            f"lower rise was {max(r['lower_rise_mm'] for r in lower):.3f} mm and",
            f"center drift {max(r['lower_drift_mm'] for r in lower):.3f} mm.",
            f"Peak measured finger force on that layer was {max(r['lower_touch_N'] for r in lower):.3f} N.",
            "Keep a distinction between locally raising the top layer and",
            "sorting a mixed pile. The drive also develops much more than",
            "the 2.3 N request in several holds. Test force and surface",
            "damage on coupons before using garments.","",
            "## F36c · does more closing time help?","",
            "At 1.61 s the original single-layer stepped edge motion",
            f"had {front[4]['early_gap_mm']:.2f} mm between faces on M1 against",
            f"{front[3]['early_gap_mm']:.2f} mm on the direct control.",
            "Keep the eight M1 starts at 36 mm. The first schedule is",
            "the old 1 s close and 5.60 s total. Then compare a 1.4 s",
            "stationary pause and a 2.4 s close without that pause.",
            "Both take 7.65 s with a 1.65 s opening. All eight repeats",
            "reproduce the old scores, sampled curves and flags exactly.",
            "Rows below include them. They add no independent starts.","",
            "| Start | Pieces | Site | Pad | Schedule | Pre-contact % | Gap mm | Ridge mm | Half rate mm/s | Held mm | Drift mm | Pass |",
            "|---:|---:|---|---|---|---:|---:|---:|---:|---:|---:|---|"]
    for r in later:
        drift=f"{r['slide_mm']:.2f}" if r["slide_mm"] is not None else "—"
        lines.append(f"| {r['case']} | {r['layers']} | {r['site']} | {r['face']} | {r['timing']} | "
                     f"{r['both_pre_pct']:.1f} | {r['lift_gap_mm']:.2f} | {r['lift_ridge_mm']:.2f} | "
                     f"{r['differential_mm_s']:.2f} | {r['hold_min_mm']:.2f} | {drift} | "
                     f"{'yes' if r['strict_pass'] else 'no'} |")
    lines+=["","Pre-contact is the fraction with ≥0.05 N at both sides",
            "during the last 50 ms before lift. Ridge height is relative",
            "to the original top-layer low point. Negative values can",
            "occur after settling. The 0.46 mm empty gap on starts 25",
            "and 28 is near the stop despite measured pre-contact.","",
            "The two longer schedules recover only start 37, a two-layer",
            "center pick. They each pass 3/8 against 2/8 originally.",
            "Start 4 develops about 4.4 mm of ridge and then loses it.",
            "The corresponding center pick 16 retains the ridge but",
            "slips farther after either timing change. The slower motion",
            "offers no edge benefit here. Keep the shorter schedule as",
            "a control. Move both fingertips onto the material and test the",
            "new stem mass across insets before attempting a fold.","",
            "Replay and regenerate via the recipes in the run records and",
            "`python -m scripts.bite_report`. The staged comparisons",
            "remain numerical and use no camera or full arm dynamics.","",
            *device_report(g["rackpick"]+g["rackdelay"]),*sources(g)]
    (E/"bite.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        report(groups(INPUTS))
