"""F36l. Do the same material sites stay between the fingers?"""
from itertools import combinations
import numpy as np

from robot.storage import Budget
from scripts import bite_report,mesh_report,sites_report,spring_transfer
from scripts.patch_trials import SELECTED
from scripts.cloth_report import E,groups,write_table,style,save,plt,COLORS,sources,device_report,NUMERICAL
from scripts.drive_sample import high,low

INPUTS="rackpick patchcloth midcloth"
GRID=sites_report.GRID
METHODS=("Prior","Staged A","Middle A","Middle B")
TITLES=("One · step 36","One · step 22","Two · full 36","Two · step 36")


def observe(r,g):
    c,m=r["initial"],r["metrics"]
    prior=r["batch"]=="patchcloth"
    assert c["series"]["plant"]=="m1" and c["dt"]==1./96000. and c["patch_audit"]
    grid=((25,2),(25,4),(49,2)).index((c["mesh"][0],c["order"]))
    case=c["matched_case"]
    data=bite_report.entry(r,g["rackpick"][case],"packed" if prior else "packed155")
    q=m["jaw_drive"][0]
    b=q.get("bus")
    assert prior==(b is None)
    if prior:
        label=0
    else:
        label=(1 if c["series"]["spring"]=="staged" else 2) if c["jaw_tags"]=="a" else 3
        assert c["jaw_wire"]=="three" and b["apply_us"]==750
        assert b["read_us"]==(250 if label==3 else 0) and b["reads"]==b["writes"]==5600
    from robot.machine import DESIGNS
    from robot.package import slide_mass
    mass=1000.*slide_mass(DESIGNS[c["design"]])
    assert prior==("slide_mass_g" not in m)
    assert abs(m.get("slide_mass_g",109.)-mass)<.00001
    s=m["material_patch"]
    assert s["legacy"]["count"]==m["patch_size"] and s["frames"]==128
    assert abs((s["legacy"]["simultaneous_mm"] or 0.)-(m["slide_mm"] or 0.))<.001
    near=sites_report.unpack(s,"near")
    data.update(level=grid,grid=GRID[grid],method=METHODS[label],ordinal=r["case"],
        mass_g=mass,read_us=b and b["read_us"],apply_us=b and b["apply_us"],
        numerical=bool(set(r["events"]).intersection(NUMERICAL)),near_n=len(near),
        near_mm=s["near"]["simultaneous_mm"],lift_mm=s["lift_mm"],separation_mm=s["separation_mm"])
    for p,k in enumerate(("left","right")):
        loaded=sites_report.unpack(s,k)
        h=s["loaded"][p]
        assert h["nearby"]==len(near.keys() & loaded.keys())
        assert h["mid"]["count"]==len(loaded)
        data[k+"_n"]=len(loaded)
        data[k+"_near"]=h["nearby"]
        data[k+"_mm"]=h["pad"]["simultaneous_mm"]
        data[k+"_mid_mm"]=h["mid"]["simultaneous_mm"]
        for name,vals in m["interface"].items():
            data[k+"_"+name]=vals[p]
    return data


def results(g):
    assert [r["initial"] for r in g["patchcloth"]]==list(sites_report.cases())
    assert [r["initial"] for r in g["midcloth"]]==list(spring_transfer.pinch())
    rows=[]
    loc={}
    for r in g["patchcloth"]+g["midcloth"]:
        d=observe(r,g)
        key=d["method"],d["case"],d["level"]
        assert key not in loc
        loc[key]=d,r
        rows.append(d)
    pairs=[]
    sites=[]
    def compare(left,right,label):
        x,r=loc[left]
        y,s=loc[right]
        if left[2]==right[2]:
            assert r["assets_sha256"]==s["assets_sha256"]
        frame=mesh_report.check(x,y,label)
        frame.update(method_1=x["method"],method_2=y["method"],grid_1=x["grid"],grid_2=y["grid"])
        pairs.append(frame)
        for kind in sites_report.SET:
            piece=sites_report.compare(r,s,kind,(x["level"],y["level"]))
            sites.append(dict(**piece,comparison=label,method_1=x["method"],method_2=y["method"]))
    for k in SELECTED:
        for method in METHODS[:3]:
            for a,b in combinations(range(3),2):
                compare((method,k,a),(method,k,b),{(0,1):"Samples",(0,2):"Mesh",(1,2):"Both"}[a,b])
        for a in range(3):
            compare(("Prior",k,a),("Staged A",k,a),"Reach and clock")
            compare(("Staged A",k,a),("Middle A",k,a),"Spring")
        compare(("Middle A",k,1),("Middle B",k,1),"Slot")
    assert len(rows)==40 and len(pairs)==64 and len(sites)==192
    return rows,pairs,sites


def plot(g):
    rows,_,_=results(g)
    fig,axes=plt.subplots(2,2,figsize=(12.4,7.4))
    fig.subplots_adjust(left=.069,right=.98,bottom=.128,top=.78,hspace=.44,wspace=.184)
    fig.text(.03,.944,"Passing a pickup does not settle which part of the cloth was held",fontsize=16.,weight="bold")
    fig.text(.03,.883,"M1 motor    /    flat 240 × 180 mm sample    /    one or two pieces    /    openings in mm    /    guide through three pressure and mesh settings",fontsize=9.4,color="#455d6b")
    for ax,label,key in zip(axes.flat,("Material near the grip (mm)","Initially loaded material on left pad (mm)",
                           "Peak slide speed (mm/s)","Peak spring reaction (N)"),
                           ("slide_mm","left_mm","slider_mm_s","spring_N")):
        for v in (2.5,5.5,8.5):
            ax.axvline(v,ls=":",c="#667b8a",lw=.75)
        ax.set_title(label,loc="left",fontsize=11.)
        ax.set(xlim=(-.5,11.5),xticks=[1,4,7,10],xticklabels=TITLES)
        ax.tick_params(axis="x",labelsize=9.)
        if key in ("slide_mm","left_mm"):
            ax.set_ylim(-.65,12.75 if key=="slide_mm" else 5.)
            if key=="slide_mm":
                ax.axhline(12.,ls="--",c="#963f2b",lw=1.)
        for j,method in enumerate(METHODS):
            q=[r for r in rows if r["method"]==method]
            x=np.array([SELECTED.index(r["case"])*3+r["level"] for r in q])+.16*(j-1.5)
            y=np.array([np.nan if r[key] is None else r[key] for r in q])
            ax.scatter(x,y,c=COLORS[j],s=23,marker=("o","s","^","D")[j],label=method,zorder=3)
            missing=np.isnan(y)
            ax.scatter(x[missing],np.full(missing.sum(),-.35),marker="x",c=COLORS[j],s=29,zorder=3)
    fig.legend(*axes[0,0].get_legend_handles_labels(),ncol=4,fontsize=8.7,frameon=False,
               loc="center right",bbox_to_anchor=(.977,.84))
    fig.text(.055,.024,"Within each group, left to right     10 mm Q2    /    10 mm Q4    /    5 mm Q2. Crosses below zero indicate no patch. Prior uses the shorter hand with local updates.",
             color="#455d6b",fontsize=9.)
    save(fig,"midcloth")


def report(g):
    rows,pairs,sites=results(g)
    new=[r for r in rows if r["batch"]=="midcloth"]
    mid=[r for r in new if r["method"]=="Middle A"]
    both=[r for r in new if r["layers"]==2 and r["method"].startswith("Middle")]
    assert sum(r["passed"] for r in new)==27 and len(mid)==12 and all(r["strict_pass"] for r in mid+both)
    assert all(r["lower_touch_N"]==0. and r["lower_dwell_N"]==0. for r in both)
    assert all(not r["agreement"] for r in pairs if r["method_1"]==r["method_2"])
    assert [r["ordinal"] for r in new if not r["passed"]]==[4]
    sample=next(s for s in sites if s["case"]==40 and s["kind"]=="left"
                 and s["method_1"]==s["method_2"]=="Middle A" and s["comparison"]=="Samples")
    assert sample["shared"]==0
    lines=["# F36l · spring transfer to the longer cloth hand","",
        "![Pickup, loaded sites and power](figures/midcloth.svg)","",
        "The Middle spring clears all fourteen individual checks. The",
        "original Staged spring clears eleven of twelve on the same arm.",
        "None of the twelve Middle grid pairs meets the complete numerical",
        "agreement test. Keep the positive results as guided pickup trials.",
        "They cannot establish reliable separation or a hardware advantage.","",
        "The [stop check](seat.md) passed 48/48 for Middle on CUDA.",
        "Here the shaft drives both slides on an unbroken, flat, dry surface.",
        "Every shot uses the M1 motor, 96 kHz and the same four original",
        "starts. Prior uses 109 g slides and local updates. Staged A",
        "changes to 116.33 g slides, 155 mm reach and the shared link.",
        "Middle A changes the spring and its matching inverse. Middle B",
        "delays the jaw read by 250 µs on the 10 mm Q4 case only. Both",
        "slots apply at 750 µs and log 5,600 transactions. No opening,",
        "timing, aperture, force or slip gate was relaxed.","",
        "## Changing one setting and checking numerical agreement","",
        "Each numerical comparison reuses the [F36d limits](mesh.md).",
        "Grid comparisons include pressure sampling alone, mesh alone",
        "and refinement with a simultaneous sampling change. Agreement",
        "is a diagnostic for the other contrasts, where behavior may",
        "change intentionally. All failures remain in both groups.","",
        "| Comparison | Same events | All differences in band | Both pass and agree |",
        "|---|---:|---:|---:|"]
    for k in (*METHODS[:3],"Reach and clock","Spring","Slot"):
        if k in METHODS:
            q=[r for r in pairs if r["method_1"]==r["method_2"]==k]
            label=k+" across grids"
        else:
            q=[r for r in pairs if r["comparison"]==k]
            label=k
        lines.append(f'| {label} | '+" | ".join(f'{sum(r[name] for r in q)}/{len(q)}'
                     for name in ("same","agreement","qualifies"))+" |")
    lines+=["","## Middle A, all four starts","",
        "| Start | Grid | Near (mm) | Loaded L / R (mm) | Hold L / R (N) | Mass raised (%) | Lower rise (mm) | Spring (N) |",
        "|---|---|---:|---:|---:|---:|---:|---:|"]
    for k,title in zip(SELECTED,TITLES,strict=True):
        for r in (r for r in mid if r["case"]==k):
            rise="—" if r["layers"]==1 else f'{r["lower_rise_mm"]:.3f}'
            lines.append(f'| {title} | {r["grid"]} | {r["slide_mm"]:.3f} | {r["left_mm"]:.3f} / {r["right_mm"]:.3f} | '+
                f'{r["hold_left_N"]:.3f} / {r["hold_right_N"]:.3f} | {r["raised_pct"]:.2f} | {rise} | {r["spring_N"]:.2f} |')
    lines+=["","One or two denotes layers. Step has a 14 mm cutback. Full",
        "is the broad face. Numbers after the face are opening in mm.",
        "Near is the original patch drift gate. Loaded follows initially",
        "loaded material relative to that pad in [reference coordinates](sites.md).",
        "Both are the largest simultaneous p90 excursion in the lift window.","",
        "Cases 4 and 5 share the coarse two-layer full-face start.",
        "Staged A has no acquired patch, no sustained contact and zero",
        "raised mass. Middle A acquires it. Across all the Middle two-layer",
        f'tests the lower piece rises by at most {high(both,"lower_rise_mm"):.3f} mm',
        f'and moves {high(both,"lower_drift_mm"):.3f} mm at its center. No finger',
        "force is recorded on that piece. There are only two flat layers.",
        "Pile separation and selection of a particular garment remain open.","",
        "The stepped two-layer setting changes from 0.473 to 10.237 mm",
        "near-patch drift with denser sampling on the same mesh. At Q4",
        "the initially loaded left material moves only 0.151 mm in the",
        "pad frame. Even the identity of those loaded points changes.",
        f'The coarser and denser rules load {sample["n_1"]} and {sample["n_2"]} left-side points',
        "on their common 5 mm lattice, with **no overlap**. The contact",
        "comparison has missing support. Do not report this as zero slip.",
        "Keep the original 2 mm comparison and 12 mm trial limits.","",
        "Next separate the pressure quadrature from the mesh pattern",
        "and check the central ridge under diagonal shifts. Retain the",
        "old [materials and bending limitations](cotton.md) and both motors.",
        "No claim of arm tracking or wet grip transfer follows from these lifts.","",
        "[40 rows](midcloth.csv), [64 comparisons](midcloth_pairs.csv) and",
        "[192 matched sets](midcloth_sites.csv) include the twelve prior",
        "observations and all 28 new attempts. Reproduce with",
        "`python -m scripts.midcloth_report`.","",
        *device_report(g["midcloth"]),*sources({k:g[k] for k in ("midcloth","patchcloth")}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        for name,rows in zip(("midcloth","midcloth_pairs","midcloth_sites"),results(g),strict=True):
            write_table(E/(name+".csv"),rows)
        style()
        plot(g)
        (E/"midcloth.md").write_text(report(g))
