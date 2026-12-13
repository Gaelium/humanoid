"""Independent physical error and throughput on published free-hanging cotton."""
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,sources,style,save,E,write_table,plt,COLORS,device_report,NUMERICAL
from scripts.material_report import base
from scripts.marker_shell import develop,directions,refine,transfer,moving

PRIMARY="biaspull hangcpu hangbase hangproof hangwide hangstep hangtest"
INPUTS=PRIMARY+" motioncheck"
MOTION=PRIMARY.split()[1:]
VALUES=("duration_s","total_intervals","unused_intervals","frames","free_points","initial_strain",
        "strain","speed_m_s","pin_mm","rmse_mm","baseline_mm","p95_mm","worst_mm","hem_mm",
        "within_3mm","vf_N","ee_N","travel_mm","driver_mean_weight_N","stop_s")
LABELS=("Short · full","Long · full","Short · 40 mm","Long · 40 mm","Bias · 40 mm")


def measured(r):
    c,m=r["initial"],r["metrics"]
    if "rmse_mm" in m:
        assert m["frames"]==m["total_intervals"]-m["unused_intervals"]-59
        assert m["free_points"]==(10 if "_A3_" in c["trial"] else 18)
        assert m["pin_mm"]<=.1
        for event,bad in (("rigid_better",m["rmse_mm"]>=m["baseline_mm"]),
                          ("rmse",m["rmse_mm"]>15.),("tail",m["p95_mm"]>30.)):
            assert (event in r["events"])==bad
        # Free RMS is also the RMS of the marker-wise deviations.
        assert abs(np.linalg.norm(m["errors_by_marker_mm"])/np.sqrt(m["free_points"])-m["rmse_mm"])<1.e-6
    else:
        assert "solver" in r["events"] and "clock" in r["events"]
    return dict(**base(r),trial=c["trial"],setting=r["case"],fit_id=c.get("fit_id"),
                weft_N_m=c.get("weft"),shear_N_m=c.get("shear"),linear_drag=c["air"],
                diagonal=c.get("diagonal","alternate"),skin_mm=1000*c["skin"],
                observed=bool("rmse_mm" in m),numerical=bool(NUMERICAL.intersection(r["events"])),
                passed=r["outcome"]=="pass",worker_mib=r["worker_peak_kib"]/1024,
                driver_peak_N=max(m.get("driver_peak_N",[None])),
                driver_frame_peak_N=max(m.get("driver_frame_peak_N",[None])),
                **{k:m.get(k) for k in VALUES})


def pulls(g):
    rows=[]
    for r,ref in zip(g["biaspull"],directions(),strict=True):
        c,m=r["initial"],r["metrics"]
        assert all(c[k]==v for k,v in ref.items())
        assert m["numerical_pass"] and abs(m["error"]-abs(m["strain_mean"]-c["target"]))<1.e-6
        test=c["direction"].title()+(" · full" if c["width"] is None else " · 40 mm")
        assert test in LABELS
        rows.append(dict(**base(r),setting=r["case"],test=test,shear_N_m=c["shear"],weft_N_m=c["weft"],
                         measured_pct=100*c["target"],extension_pct=100*m["strain_mean"],
                         error_pp=100*m["error"],theory=m.get("theory"),relative=m.get("relative"),
                         passed=r["outcome"]=="pass",load_N=c["load"],span_mm=m["span_mm"]))
    return rows


def results(g):
    assert [len(g[k]) for k in PRIMARY.split()]==[40,1,1,1,24,7,15]
    fit=g["hangwide"]
    for r,choice in zip(fit,develop(),strict=True):
        c=r["initial"]
        assert all(c[k]==v for k,v in dict(moving(),skin=.0045,**choice).items())
    best=sorted((r for r in fit if not set(r["events"]).intersection(NUMERICAL)),
                key=lambda r:(r["metrics"]["rmse_mm"],r["case"]))[:2]
    assert [r["case"] for r in best]==[3,7]
    assert [r["initial"] for r in g["hangstep"]]==refine(best)
    assert [r["initial"] for r in g["hangtest"]]==transfer(best[0])
    for a,b in (("hangcpu","hangbase"),("hangproof","hangwide")):
        x,y=g[a][0],g[b][0]
        assert x["assets_sha256"]==y["assets_sha256"]
        assert dict(x["initial"],device="cuda:0")==y["initial"]
    data=[measured(r) for name in MOTION for r in g[name]]
    return pulls(g),data


def paired(g):
    """Match free points, source prefix length and comparison estimator."""
    out=[]
    for a in g["hangtest"][:3]:
        trial=a["initial"]["trial"]
        v=[r for r in g["motioncheck"] if r["initial"]["trial"]==trial]
        assert len(v)==2
        m=a["metrics"]
        for b in v:
            assert all(b["metrics"][k]==m[k] for k in ("baseline_mm","frames","free_points"))
        out.append(dict(trial=trial,shell=a["id"],vbd1=v[0]["id"],vbd2=v[1]["id"],
                        rigid_mm=m["baseline_mm"],shell_mm=m["rmse_mm"],
                        vbd1_mm=v[0]["metrics"]["rmse_mm"],vbd2_mm=v[1]["metrics"]["rmse_mm"]))
    return out


def plot(g):
    z,records=results(g)
    hold=[r for r in records if r["phase"]=="hangtest"]
    fig=plt.figure(figsize=(13.7,8.4))
    fig.subplots_adjust(left=.08,top=.805,bottom=.174,right=.97,hspace=.61,wspace=.43)
    fig.suptitle("A better fit still misses twelve of fifteen cotton motions",size=17.8,x=.028,y=.957,weight="bold",ha="left")
    fig.text(.03,.89,"Published free-hanging fabric    /   Only the two measured top corners are driven    /   120 Hz comparison    /   No robot or grasp")
    grid=fig.add_gridspec(2,2,width_ratios=[1.03,1.25])
    a=fig.add_subplot(grid[0,0])
    b=fig.add_subplot(grid[1,0])
    d=fig.add_subplot(grid[:,1])
    for j,label in enumerate(LABELS):
        for k,n in enumerate(("17x25","33x49")):
            sub=[r for r in z if r["test"]==label and r["grid"]==n]
            assert len(sub)==4
            a.plot([r["shear_N_m"] for r in sub],[r["error_pp"] for r in sub],
                   marker="o" if k==0 else "s",c=COLORS[j],ms=4,ls="--" if k==0 else "-",
                   lw=1.25,label=label if k==1 else None)
    a.axhline(.2,lw=.8,c="#5c5c66",ls=":")
    a.set(title="Same pulls, different grip widths",xlabel="Assumed shear rigidity (N/m)",
          ylabel="Absolute error (pp)",xticks=[100,400,800,1600])
    a.legend(fontsize=8.4,frameon=False,loc="upper right",ncol=2)
    for j,(series,col) in enumerate((("shell",1),("rigid",2))):
        curves=[r["metrics"]["bins_mm"] for r in g["hangtest"][:3]]
        for k,(r,name) in enumerate(zip(curves,("Fast shake","Fast twist","Slow twist"),strict=True)):
            points=np.asarray(r)
            b.plot(points[:,0],points[:,col],color=COLORS[(1,0,2)[k]],ls="-" if j==0 else ":",
                   lw=1.1,label=name if j==0 else None,alpha=1. if j==0 else .6)
    b.legend(fontsize=8.3,ncol=3,frameon=False,loc="upper center")
    b.set(title="A3 hanger transfer, 0.25 s bins",xlabel="Bin start (s)",ylabel="Free RMS (mm)")
    b.set_ylim(top=b.get_ylim()[1]*1.2)
    for i,r in enumerate(hold):
        y=14-i
        x=r["rmse_mm"]
        c=COLORS[0 if r["passed"] else 1]
        d.plot([x,r["p95_mm"]],[y,y],color=c,lw=1.25)
        d.plot(r["p95_mm"],y,"|",color=c,ms=7.)
        d.plot(r["baseline_mm"],y,"D",mfc="white",mec="#48536a",ms=4.)
        d.plot(x,y,"o",mfc=c,mec=c,ms=5.2)
    def short(r):
        _,size,action,rate,rig=r["trial"].split("_")
        return f"{size}   {rig}   {rate} {action}"
    d.set(title="Every held-out motion",yticks=range(15),yticklabels=[short(r) for r in hold[::-1]],
          xlabel="Error on free markers (mm)",ylim=(-.6,14.7))
    d.tick_params(axis="y",labelsize=8.6)
    d.axvline(15.,lw=1.,ls="--",c="#687788")
    d.axvline(30.,lw=1.,ls=":",c="#687788")
    d.axhline(7.5,color="#abb9c4",lw=.7)
    fig.text(.035,.089,"Pulls    /    Circle 17 × 25, square 33 × 49. Full-edge curves overlap at zero. Dotted limit 0.2 pp.      Time series    /    Shell solid, rigid dotted.",fontsize=9.2)
    fig.text(.035,.044,"Transfer    /    Dots RMS, ticks 95th percentile, diamonds rigid RMS. Green clears all gates. Lines at 15 and 30 mm. One A2 file uses the complete prefix.",fontsize=9.2)
    save(fig,"cotton")

def report(g):
    z,rows=results(g)
    pairs=paired(g)
    write_table(E/"biaspull.csv",z)
    write_table(E/"cotton.csv",rows)
    write_table(E/"cotton_pairs.csv",pairs)
    plot(g)
    def stage(name):
        return [r for r in rows if r["phase"]==name]
    def count(z):
        return f"{sum(r['passed'] for r in z)}/{len(z)}"
    def maximum(z,k):
        return max(r[k] for r in z if r[k] is not None)
    def fnum(r,key):
        return "—" if r[key] is None else f"{r[key]:.3f}"
    fits=stage("hangwide")
    stable=[r for r in fits if not r["numerical"]]
    best=min(stable,key=lambda r:r["rmse_mm"])
    test=stage("hangtest")
    nbeat=sum(r["baseline_mm"]>r["rmse_mm"] for r in test)
    lines=["# Cotton ground truth and shell resolution","",
        "![Cotton marker transfer and material sensitivity](figures/cotton.svg)","",
        f"**{count(test)} passed.** The model beat translation and yaw of the initial",
        f"shape on {nbeat}/15 new movements. No movement put every free point",
        "within 3 mm. This is a fabric model check using controlled driving",
        "points. No robot hand, grasp geometry or household test is involved.","",
        "## Reference","",
        "Franco Coltraro, Júlia Borràs, Maria Alberich-Carramiñana and",
        "Carme Torras, [tracking cloth deformation](https://fcoltraro.github.io/projects/dataset/),",
        "[measurement archive](https://doi.org/10.5281/zenodo.14644526),",
        "[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).",
        "The [local setup](../accelerated/README.md) verifies the unmodified",
        "archive. We report aggregate simulation errors after reordering",
        "coordinates and measuring distances on the authors’ cotton samples.",
        "Source tracks stay local. Only the first slow A3 hanger prefix",
        "selected the parameters in this study. Three test motions also",
        "appeared in the prior [Newton VBD comparison](markers.md).",
        "These are transfers to other movements of measured specimens,",
        "with no blind sample of garment properties.","",
        "## F23d · the clamp matters","",
        "The axes use the full-edge 4.903325 N readings to set the two",
        "moduli to 1459.323 and 2751.585 N/m. The measured strains for",
        "the short, long and bias pulls are 0.8%, 0.6% and 1.0%. The",
        "full-edge comparisons are identification checks. The 40 mm",
        "edge loading is an alternative interpretation of the test.",
        "The ±0.2 percentage point band is fixed. All 40 integrations",
        "passed the numerical checks. See the [prior coupon method](coupons.md)",
        "and [40 outputs](biaspull.csv). The table gives predicted strain,",
        "in percent, at each grid and shear rigidity.","",
        "| Grid | Shear N/m | Short full | Long full | Short 40 | Long 40 | Bias 40 |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for i in range(0,len(z),5):
        cell=z[i:i+5]
        by={r["test"]:r for r in cell}
        assert set(by)==set(LABELS)
        lines.append(f"| {cell[0]['grid']} | {cell[0]['shear_N_m']:.0f} | "+
                     " | ".join(f"{by[l]['extension_pct']:.3f}" for l in LABELS)+" |")
    lines+=["",f"Full-edge checks passed {count([r for r in z if 'full' in r['test']])}.",
            f"Localized pulls passed {count([r for r in z if '40 mm' in r['test']])}.",
            "A full-edge fit cannot resolve grip width, clamp geometry or",
            "bias behavior. The smallest bias error remains outside the",
            "band. Measure the actual clamped width and extension between",
            "fiducials before selecting an orthotropic material.","",
            "## F26a · independent shell","",
            "Drive only the measured two upper markers at 120 Hz with",
            "linear interpolation. Start with a bilinear interpolation of",
            "the original marker field, gravity, self-contact and elastic",
            "triangles. Only free points enter the placement error. After",
            "0.5 s, require free RMS ≤15 mm, 95th percentile ≤30 mm,",
            "free RMS below rigid motion and ≤0.1 mm at the two driven",
            "corners. The first search reserve was 2.5 mm. The maximum",
            "displacement before refit reached 1.831 mm, which exceeds",
            "half the reserve. Retain the invalid pair. Use the wider",
            "4.5 mm search with five integration steps between updates.","",
            "| Search mm | Backend | Steps/s | Sim s/s | Setup s | Timed s | Host MiB | RMS mm |",
            "|---|---|---:|---:|---:|---:|---:|---:|"]
    for name in ("hangcpu","hangbase","hangproof","hangwide"):
        r=stage(name)[0]
        lines.append(f"| {r['skin_mm']:.1f} | {r['device']} | {r['steps_s']:.0f} | "
                     f"{r['sim_s_per_s']:.3f} | {r['setup_s']:.2f} | {r['wall_s']:.3f} | "
                     f"{r['worker_mib']:.1f} | {r['rmse_mm']:.3f} |")
    cpu=stage("hangproof")[0]
    gpu=fits[0]
    lines+=["",f"The adequate search ran {gpu['steps_s']/cpu['steps_s']:.1f} times as many steps per second",
            "on CUDA in the single paired example. Host and board activity",
            "vary. This is no general speed ratio. Floating-point force",
            f"accumulation and trajectory differences leave {abs(gpu['rmse_mm']-cpu['rmse_mm']):.3f} mm",
            "between free RMS readings. Both miss the same gates.","",
            f"Among {len(fits)} combinations on the first 5 s, {len(stable)} were numerically",
            f"usable and {count(fits)} passed. Every directional fit and the",
            "stiffest isotropic bend stopped. The original solver flag",
            "combines a speed guard and invalid arithmetic. The first saved",
            "observation for each stop is at 0.05 s. Distinguish these",
            "causes on new runs. Do not rank any stop as a successful fit.","",
            f"The selected configuration is {best['id']}. Its RMS was",
            f"{best['rmse_mm']:.3f} mm compared with {best['baseline_mm']:.3f} mm for rigid motion.",
            "It uses 1800 N/m, a 0.04 mN m hinge parameter, 1 N s/m³",
            "linear normal drag and no quadratic drag. The runner-up",
            "uses a 0.16 mN m hinge parameter. The ordinary grasp tests",
            "use a different air model. No calibration transfers silently.","",
            "| Fit | Grid | kHz | Diagonal | Self | RMS mm | Tail mm | Event |",
            "|---|---|---:|---|---|---:|---:|---|"]
    for r in [fits[3],fits[7],*stage("hangstep")]:
        key=r["fit_id"] or r["id"]
        lines.append(f"| {int(key.split('-')[1])} | {r['grid']} | {r['Hz']/1000:g} | {r['diagonal']} | "
                     f"{'on' if r['self_contact'] else 'off'} | {fnum(r,'rmse_mm')} | {fnum(r,'p95_mm')} | "
                     f"{r['events'] or 'pass'} |")
    ctrl=stage("hangstep")[-1]
    fine=stage("hangstep")[4]
    lines+=["","Both fixed-grid time refinements meet the 3 mm RMS and",
            "5 mm tail change limits. The 33 × 49 runs stopped.",
            "A completed 65 × 97 test cannot establish convergence over",
            f"this gap. It reached {fine['vf_N']:.4f} N in vertex to face contact.",
            f"Omitting self-collision at 17 × 25 changed free RMS by {abs(best['rmse_mm']-ctrl['rmse_mm']):.3f} mm",
            "even though no comparable contact force was recorded on that",
            "grid. Floating-point replay variation needs its own test.","",
            "## F26b · transfer to other movements","",
            "A3 uses 283 × 412.5 mm, 17 × 25 vertices and ten free",
            "markers. A2 uses 408 × 551 mm, 25 × 33 and eighteen free",
            "markers. All run at 24 kHz. Prefixes and material parameters",
            "were frozen before scoring the fifteen tests. The A2 slow",
            "hand twist uses frame zero through frame 1381. Missing readings",
            "after this omit 682 intervals. No values are imputed.","",
            "| Size, movement, driver | Scored frames | Rigid mm | RMS mm | Tail mm | Within 3 mm | Miss |",
            "|---|---:|---:|---:|---:|---:|---|"]
    for r in test:
        label=r["trial"].replace("cotton_","").replace("_"," ")
        lines.append(f"| {label} | {r['frames']} | {r['baseline_mm']:.2f} | {r['rmse_mm']:.2f} | "
                     f"{r['p95_mm']:.2f} | {100*r['within_3mm']:.2f}% | {r['events'] or 'pass'} |")
    lines+=["",f"Peak instantaneous driver reaction {maximum(test,'driver_peak_N'):.3f} N, maximum",
            f"norm of the frame average {maximum(test,'driver_frame_peak_N'):.3f} N. Linear interpolation",
            "changes commanded velocity at frame knots. Neither figure",
            "estimates the pressure of a robot grip. The driven position",
            f"error stayed below {maximum(test,'pin_mm')+.000001:.6f} mm at stored precision.",
            f"Peak vertex-face and edge-edge forces {maximum(test,'vf_N'):.3f} and {maximum(test,'ee_N'):.3f} N.",
            "These transfers do not exercise strong self-contact.","",
            "| A3 hanger | Rigid mm | VBD 1 mm | VBD 2 mm | Shell mm |",
            "|---|---:|---:|---:|---:|"]
    for r in pairs:
        lines.append(f"| {r['trial'].split('_')[2]} {r['trial'].split('_')[3]} | {r['rigid_mm']:.3f} | "
                     f"{r['vbd1_mm']:.3f} | {r['vbd2_mm']:.3f} | {r['shell_mm']:.3f} |")
    lines+=["","All three common RMS errors decrease from both earlier",
            "models. None qualifies. The solvers use different meshes,",
            "contact models, fitted parameters and clocks. Compare these",
            "implementations on the matched files only.","",
            "[All 49 solver records](cotton.csv) · [Three matched starts](cotton_pairs.csv).",
            "Regenerate from the compact records with `python -m scripts.cotton_report`.",
            "For replays use the licensed local download. The two CPU",
            "controls run in the isolated Warp environment.","",
            *device_report([r for name in PRIMARY.split() for r in g[name]]),"",
            *sources(g)]
    (E/"cotton.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        style()
        report(groups(INPUTS))
