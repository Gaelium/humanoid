"""Regenerate the public marker and material error tables from frozen evidence."""
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,sources,save,write_table,perf,device_report,E,style,plt,COLORS
from scripts.materials import candidates,valid

MOTION="hangerpilot hangertune hangergrid hangerstep motioncheck"
SAMPLES="fabriclab shellcpu shellgrid"


def flatten(g):
    return [r for group in g.values() for r in group]


def base(r):
    c=r["initial"]
    return dict(id=r["id"],phase=r["batch"],device=c["device"],solver=c["model"],
                result=r["outcome"],events=" ".join(r["events"]),grid="x".join(map(str,c["mesh"])),
                Hz=round(1/c["dt"]),iterations=c.get("iterations"),E_N_m=c["modulus"],
                bend_Nm=c["bend"],pressure=c.get("pressure",0.),self_contact=c.get("self_collision",False),
                contact_gap=c.get("gap"),**perf(r))


def motion_table(r):
    c,m=r["initial"],r["metrics"]
    cols="frames free_points strain pin_mm baseline_mm rmse_mm p50_mm p95_mm worst_mm hem_mm within_3mm"
    return dict(base(r),trial=c["trial"],from_id=c.get("calibration"),stable=valid(r),
                **{k:m[k] for k in cols.split()})


def tests_table(r):
    c,m=r["initial"],r["metrics"]
    cols=("strain end_speed95_m_s ballistic_mm com_mm strain_mean strain_span theory relative "
          "apparent_mu expected_mu creep_mm travel_error_mm drape center_mm raster_error plate_m2")
    return dict(base(r),task=c["task"],mu=c["friction"],load_N=c.get("load"),
                pull=c.get("direction"),width_m=c.get("width"),target=c.get("target"),
                plate_ratio=c.get("plate_ratio"),numerical_pass=m.get("numerical_pass"),
                **{k:m.get(k) for k in cols.split()})


def differences(g):
    # Pair grids only within the same source parameter set and observed interval.
    by_case=[]
    for k in (0,1):
        grid=g["hangergrid"][10*k:10*(k+1)]
        rate=g["hangerstep"][4*k:4*(k+1)]
        pairs=[("mesh",grid[i],grid[i+4]) for i in range(4)]
        pairs+=[("mesh",grid[7],grid[8])]
        pairs+=[("rate",grid[i],grid[i+2]) for i in (0,1,4,5)]
        pairs+=[("rate",grid[7],grid[9]),("rate",rate[0],rate[1])]
        pairs+=[("iterations",grid[i],grid[i+1]) for i in (0,2,4,6)]
        pairs+=[("iterations",grid[7],rate[0]),("iterations",grid[9],rate[1]),
                ("no self",grid[9],rate[2]),("gap",grid[9],rate[3])]
        for kind,a,b in pairs:
            dr,dp=[b["metrics"][key]-a["metrics"][key] for key in ("rmse_mm","p95_mm")]
            eligible=valid(a) and valid(b)
            by_case.append(dict(change=kind,first=a["id"],second=b["id"],delta_rmse_mm=round(dr,6),
                                delta_p95_mm=round(dp,6),stable=eligible,
                                within=eligible and max(abs(dr),abs(dp))<=2.))
    return by_case


def motion_figure(g):
    fig,axs=plt.subplots(2,2,figsize=(11.7,7.4),layout="constrained")
    for i,(axis,name) in enumerate(zip(axs.flat,["Calibration, slow shake","Fast shake","Fast twist","Slow twist"])):
        rows=[g["hangergrid"][9],g["hangergrid"][19]] if i==0 else g["motioncheck"][i-1::3]
        for j,r in enumerate(rows):
            t,err,ref=np.array(r["metrics"]["bins_mm"]).T
            if j==0:
                axis.plot(t,ref,lw=1.3,color="#364555",ls="--",label="Rigid motion")
            axis.plot(t,err,color=COLORS[j],lw=1.8,label=f"{r['initial']['modulus']:,.0f} N/m")
        axis.set_title(name,loc="left")
        axis.set(ylabel="Free marker RMSE (mm)",xlabel="Window start (s)",ylim=(0,None))
        axis.grid(axis="y",alpha=.16)
        axis.axhline(15,lw=.8,color="#384651",ls=":")
        if not i:
            axis.legend(fontsize=8,ncols=3,loc="upper left",frameon=False)
            axis.set_ylim(0,axis.get_ylim()[1]*1.20)
    fig.suptitle("Measured A3 cotton    /    Newton VBD at 1,920 Hz    ·    10 free markers, 0.25 s bins",fontsize=14)
    save(fig,"markers")


def motion():
    g=groups(MOTION)
    rows=flatten(g)
    write_table(E/"markers.csv",list(map(motion_table,rows)))
    write_table(E/"resolution.csv",differences(g))
    motion_figure(g)
    chosen=candidates()
    assert [r["case"] for r in chosen]==[21,23]
    assert not any(r["outcome"]=="pass" for r in rows)
    notes=["# Held-out fabric motion","",
        "Neither material cleared the 15 mm RMSE and 30 mm p95 gates on any of three",
        "held-out motions. The primary model lost to a rigid rotation and translation",
        "of the initial shape on all three. The secondary beat that predictor only on",
        "fast twist, by 0.26 mm. Both remain unsuitable for predicting a 3 mm grip.",
        "These are three trajectories of one measured stiff cotton sheet. The two",
        "fits share those trajectories. Frames are correlated observations.","",
        "![Marker errors](figures/markers.svg)","",
        "Use the [reference archive and attribution](../accelerated/README.md),",
        "[registered scoring](../paper/experiments.md), [full results](markers.csv)",
        "and [paired resolution changes](resolution.csv). Rebuild all analysis",
        "with `python -m scripts.material_report`. No raw marker coordinates in Git.","",
        "## Measurement","",
        "Each simulation uses the first measured shape then just two prescribed",
        "top corners from Coltraro et al. at 120 Hz. The nominal rectangle spans",
        "the observed marker field, 283 × 412.5 mm. No gripper is tested here.",
        "Ten remaining markers are compared from 0.5 s without alignment or delay.",
        "Euclidean errors are in millimeters. The final bin can be shorter than",
        "0.25 s. The full score uses every eligible frame directly. The dotted",
        "15 mm line is a reference for the complete trajectory criterion.","",
        "| Trial | Fit N/m | Frames | Rigid | RMSE | p95 | Worst | Lower row RMSE | Within 3 mm |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for r in g["motioncheck"]:
        m=r["metrics"]
        label=" ".join(r["initial"]["trial"].split("_")[2:4])
        notes.append(f"| {r['case']} · {label} | {r['initial']['modulus']:.0f} | {m['frames']} | "
                     f"{m['baseline_mm']:.2f} | {m['rmse_mm']:.2f} | {m['p95_mm']:.2f} | "
                     f"{m['worst_mm']:.2f} | {m['hem_mm']:.2f} | {m['within_3mm']:.1%} |")
    notes+=["","## Qualification before transfer","",
        "Slow shake, first five seconds only. Enabling quadratic drag took initial",
        "RMSE from 27.74 to 24.73 mm. Eight of 24 material candidates violated",
        "the peak strain gate. Among stable rows the lowest two RMSEs were 22.57",
        "and 24.34 mm, cases 21 and 23. Both used bending rigidity 0.64 mN m",
        "and drag coefficient 0.75 N s²/m⁴. Both missed the accuracy gate.","",
        "At 960 Hz and 16 iterations the primary material gave 16.69, 24.75 and",
        "79.51 mm RMSE on 17 × 25, 33 × 49 and 65 × 97. The latter two violated",
        "the strain gate. At 33 × 49 both materials required 1,920 Hz to meet",
        "the strain limit with 16 iterations. Doubling iterations there changed",
        "primary RMSE from 21.30 to 18.64 mm and p95 from 46.21 to 38.97 mm.",
        "Both changes exceed the 2 mm agreement gate. Neither removing self-contact",
        "nor doubling search distance changed this conclusion. The six transfer",
        "checks preserve the registered 16 iterations. None was used for tuning.","",
        "Model uncertainty includes imprecise clamp footprints, effective free",
        "lengths, marker mass, transverse bending and air loading. Numerical error",
        "alone is sufficient to block mechanical claims from marker prediction.",""]
    (E/"markers.md").write_text("\n".join(notes+device_report(rows)+sources(g))+"\n")


def coupons_figure(g):
    fig,axes=plt.subplots(2,2,figsize=(11.8,7.8),layout="constrained")
    a,b,c,d=axes.flat
    old=g["fabriclab"]
    new=g["shellgrid"]
    x=np.arange(5)
    a.scatter(x,[100*r["initial"]["target"] for r in old[:5]],marker="D",color="#152935",label="Measured")
    a.scatter(x,[100*r["metrics"]["strain_mean"] for r in old[:5]],marker="x",color=COLORS[1],label="Newton")
    for i in range(5):
        rng=[r["metrics"]["strain_mean"]*100 for r in new[i+1::8]]
        a.plot([i,i],[min(rng),max(rng)],color=COLORS[0],lw=2.6)
        a.scatter(i,np.mean(rng),color=COLORS[0],label="Shell" if i==0 else None,s=20)
    a.set(xticks=x,xticklabels=["Short","40 mm","Long","40 mm","Bias"],ylabel="Extension (%)",
          title="A   4.90 N across both free ends",ylim=(0,4.2))
    a.legend(ncols=3,fontsize=8,frameon=False,loc="upper left")
    for i,idx in enumerate([5,6]):
        for rows,where,key,lab in [(old,idx,"--","Newton"),(new,idx+1,"-","Shell")]:
            t,travel=np.array(rows[where]["metrics"]["trace"]).T
            b.plot(t,1000*travel,ls=key,color=COLORS[i],lw=1.9,label=f"{lab}   μ {rows[where]['initial']['friction']:g}")
    b.set(title="B   Sliding on the incline",xlabel="Time (s)",ylabel="Centroid travel (mm)")
    b.legend(fontsize=8,frameon=False)
    c.plot([100*r["metrics"]["plate_m2"]/(.297*.420) for r in old[7:]],
           [r["metrics"]["drape"] for r in old[7:]],"o-",color=COLORS[1],label="Newton")
    c.axhspan(.387,.487,color="#d6e2da",label="Measured ± 0.05")
    c.set(title="C   Uncertain drape support",xlabel="Supported fraction (%)",ylabel="Free area ratio",ylim=(.3,1))
    c.legend(fontsize=8,frameon=False)
    for grid in (17,33):
        sim=[r for r in new if r["initial"]["mesh"][0]==grid and r["initial"]["task"]=="tilt"]
        d.scatter([round(.001/r["initial"]["dt"]) for r in sim],[r["metrics"]["travel_error_mm"] for r in sim],
                  label=f"{grid} nodes across short edge",s=58,alpha=.65,marker="x" if grid==17 else "+")
    d.set(title="D   Shell against analytical slide",xlabel="Integration rate (kHz)",ylabel="Peak difference (mm)",
          ylim=(0,.11),xticks=[24,48,96])
    d.legend(fontsize=8,frameon=False)
    for ax in axes.flat:
        ax.grid(axis="y",alpha=.17)
    fig.suptitle("Coupon checks   /   Numerical agreement and measured behavior are separate tests",fontsize=14)
    save(fig,"coupons")


def coupons():
    g=groups(SAMPLES)
    cpu,new=g["shellcpu"],g["shellgrid"]
    assert all(r["metrics"]["numerical_pass"] for r in new)
    assert sum(r["outcome"]=="pass" for r in new)==24
    rows=flatten(g)
    write_table(E/"coupons.csv",list(map(tests_table,rows)))
    coupons_figure(g)
    lines=["# Force and contact metrology","",
        "VBD failed all ten F21a proxy screens. On the same assumed modulus",
        "the independent Warp shell passed all 64 numerical checks and 24/64",
        "overall. That includes eight ballistic controls without a physical",
        "material target. Only 16/56 material comparisons passed. Refinements",
        "share the same targets and are not independent experiments.","",
        "![Extension, tilt and drape](figures/coupons.svg)","",
        "[All settings and outputs](coupons.csv) · [Methods](../paper/experiments.md) ·",
        "[Reference, attribution and download](../accelerated/README.md).",
        "Rebuild with `python -m scripts.material_report`. These static and",
        "sliding controls are separate from [motion prediction](markers.md).","",
        "## How much does the boundary condition matter?","",
        "Each end sees 4.903325 N under a smooth ramp. Whole-edge and",
        "40 mm clamps bracket missing fixture dimensions. Bias uses opposing",
        "40 mm corners. The nominal A3 sheet is 297 × 420 mm. The targets come",
        "from the published stiff cotton. No robot or household measurements.","",
        "| Direction | Width | Target % | VBD % | VBD speed p95 m/s | Shell range % | Shell worst p95 m/s |",
        "|---|---|---:|---:|---:|---:|---:|"]
    for i,r in enumerate(g["fabriclab"][:5]):
        c,m=r["initial"],r["metrics"]
        s=[r["metrics"] for r in new[i+1::8]]
        e=[100*p["strain_mean"] for p in s]
        speed=max(p["end_speed95_m_s"] for p in s)
        lines.append(f"| {c['direction']} | {'40 mm' if c['width'] else 'full'} | {c['target']*100:.1f} | "
                     f"{m['strain_mean']*100:.3f} | {m['end_speed95_m_s']:.5f} | "
                     f"{min(e):.3f}–{max(e):.3f} | {speed:.5f} |")
    lines+=["","The VBD short extension looks close but the specimen was moving.",
        "The cause of the residual motion is unresolved. The independent solver",
        "matched the full-width F/(Ew) values at both resolutions, both rates",
        "per resolution and both bending settings. Its worst centroid movement",
        "under balanced forces was below 0.0003 mm. Its largest 100 ms free-fall",
        "error was 0.021 mm. Both full-width predictions satisfy numerical",
        "theory at 1,800 N/m. Only the short one satisfies the physical strain gate.",
        "The long and bias extensions are too large. A clamp width change alone",
        "more than doubled short extension. Measure the actual clamp widths",
        "before interpreting effective moduli as material properties.","",
        "## Incline and drape","",
        "The measured paper value of 0.68 is an input to one control. The 0.55",
        "row tests a transferred estimate. The onset uses the first sustained",
        "20 mm/s during a 45° ramp in 3 s. The analytic dry-friction trajectory",
        "integrates the excess acceleration after loss of static equilibrium.",
        "The same detector reports 0.5932 and 0.7245 respectively, reflecting",
        "the time to reach threshold. The shell reproduced these values and stayed",
        "within 0.074 mm of the predicted trajectory. VBD onset was 0.7947 and",
        "0.9716. Neither value is a measurement of fingertip friction.","",
        "The three disk areas were 20.0%, 33.3% and 55.5% of the sheet.",
        "VBD free-area ratios were 0.681, 0.554 and 0.804 against 0.437. Only",
        "the largest plate had final p95 speed under 50 mm/s. Changing projection",
        "pitch by a factor of two altered the ratios by at most 0.003. The",
        "experimental disk, marker mass and clamp dimensions are unresolved.",
        "F23a does not include drape or moving hands.","",
        "## Independent integration","",
        "The shell uses constant-strain triangles, separate material directions,",
        "length changes, a dot-product shear strain, and signed dihedral springs",
        "scaled by edge length divided by mean opposite altitude. The springs",
        "recover the constant-curvature strip energy apart from the free end",
        "half-cells. Elastic gradients, resultant force and torque are checked",
        "in the isolated CPU tests. Symplectic Euler updates velocity before",
        "double-precision position. Internal loads and velocities are float32.",
        "A distributed shear spring stores slip under the friction bound. The",
        "normal and shear terms include damping. No vertex is pinned in F23a.","",
        "## CPU and GPU","",
        "| Control | CPU seconds | CUDA seconds | Ratio | CPU steps/s | CUDA steps/s | Maximum metric change |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for a,k,metric in zip(cpu,[0,1,7],["ballistic_mm","strain_mean","travel_error_mm"]):
        b=new[k]
        assert dict(a["initial"],device="cuda:0")==b["initial"]
        p,q=a["performance"],b["performance"]
        change=abs(a["metrics"][metric]-b["metrics"][metric])
        lines.append(f"| {a['initial']['task']} | {p['wall_s']:.3f} | {q['wall_s']:.3f} | "
                     f"{p['wall_s']/q['wall_s']:.1f}× | {p['steps_s']:,.0f} | {q['steps_s']:,.0f} | "
                     f"{metric} {change:.6f} |")
    lines+=["","Each matched run used 425 nodes and 24 kHz. CPU worker peak was "
            f"{max(r['worker_peak_kib'] for r in cpu)/1024:.1f} MiB. Each ratio is",
            "a single timed pair, excluding JIT and graph creation. The control",
            "difference is measured on the displayed metric at stored precision.",
            "The following device totals include F21a and F23a GPU runs.",""]
    (E/"coupons.md").write_text("\n".join(lines+device_report(rows)+sources(g))+"\n")


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        style()
        motion()
        coupons()
