"""F26f. Partition hanger errors in an orthogonal moving frame. Publish aggregate values only."""
import numpy as np

from robot.storage import Budget
from scripts import marker_test
from scripts.cloth_report import E,groups,plt,write_table,style,save,COLORS,sources,device_report,perf
from scripts.drive_sample import high,low

INPUTS="footmotion errorcpu errordrive"
KINDS=("offset","amplitude","covariance")
AXES=("parallel","normal","vertical")
ROWS=("top","middle","hem")
WEIGHTS=(.2,.4,.4)


def audit(r):
    m=r["metrics"]
    d=m["residual"]
    t=np.array(d["mse_mm2"])
    path=np.array(d["profile_mm"])
    assert min(t)>=0 and d["closure_mm2"]<=.0001 and abs(t.sum()-m["rmse_mm"]**2)<.0001
    assert m["frames"]==541 and d["interior_frames"]==493 and m["free_points"]==10
    assert len(d["per_marker_mm"])==10 and d["reference_mm"]==m["baseline_mm"]
    np.testing.assert_allclose(m["errors_by_marker_mm"],d["per_marker_mm"],atol=1.1e-6,rtol=0.)
    assert len(path)==49 and min(path)==d["best_mm"]==path[d["shift_frames"]+24] and path[24]==d["centered_mm"]
    axis=np.array(d["by_axis_mm2"])
    rows=np.array(d["by_row_mm2"])
    for h in (axis.sum(axis=0),np.array(WEIGHTS)@rows):
        np.testing.assert_allclose(h,t,atol=4.e-6,rtol=0.)
    assert abs(rows[-1].sum()-m["hem_mm"]**2)<.0001
    info=dict(mse_mm2=t.sum(),hem_fraction=WEIGHTS[-1]*rows[-1].sum()/t.sum(),
              normal_bias_fraction=axis[1,0]/t.sum(),normal_fraction=axis[1].sum()/t.sum(),
              best_offset_frames=d["shift_frames"],centered_mm=d["centered_mm"],
              centered_best_mm=d["best_mm"],unshifted_motion_mm=d["response_mm"],
              closure_mm2=d["closure_mm2"],saved_closure_mm2=abs(t.sum()-m["rmse_mm"]**2))
    for j,k in enumerate(KINDS):
        info[k+"_mm2"]=t[j]
        info[k+"_fraction"]=t[j]/t.sum()
    for dim,names,v in (("axis",AXES,axis),("row",ROWS,rows)):
        for i,z in enumerate(names):
            for j,q in enumerate(KINDS):
                info[z+"_"+q+"_mm2"]=v[i,j]
            info[z+"_mm2"]=v[i].sum()
    return info


def results(g):
    checks=[]
    shifts=[]
    chords=None
    for name in ("errorcpu","errordrive"):
        for r,c in zip(g[name],marker_test.cases(name=="errorcpu"),strict=True):
            i=c["parent_case"]
            source=g["footmotion"][i]
            assert r["initial"]==c==dict(source["initial"],device=c["device"],decompose=True,parent_case=i)
            assert r["assets_sha256"]==source["assets_sha256"] and r["events"]==source["events"]
            m=r["metrics"]
            a=source["metrics"]
            assert all(k in m for k in a) and set(m)-set(a)=={"residual"}
            assert m["startup"].keys()==a["startup"].keys()
            d=m["residual"]
            if chords is None:
                chords=d["chords"]
            assert chords==d["chords"]
            z=audit(r)
            z.update(id=r["id"],prior=source["id"],index=i,seed=c["seed"],setting=c["setting"],
                     solver=c["device"],nx=c["mesh"][0],ny=c["mesh"][1],khz=round(.001/c["dt"]),
                     passed=r["outcome"]=="pass",events=" ".join(r["events"]),
                     prior_rmse_mm=a["rmse_mm"],delta_mm=m["rmse_mm"]-a["rmse_mm"],
                     equal_metrics=all(m[k]==v for k,v in a.items()),**perf(r))
            for k in ("rmse_mm","p95_mm","baseline_mm","worst_mm","hem_mm","within_3mm","pin_mm","duration_s"):
                z[k]=m[k]
            checks.append(z)
            for k,val in enumerate(d["profile_mm"]):
                shifts.append(dict(id=r["id"],frames=k-24,offset_ms=(k-24)*1000./120.,
                                   centered_mm=val,chosen=(k-24==d["shift_frames"])))
    assert len(checks)==8 and len(shifts)==392
    return checks,shifts,[dict(axis=k,**row) for k,row in zip(("down","across"),chords,strict=True)]


def plot(g):
    z,shifts,_=results(g)
    a,b=plt.subplots(1,2,figsize=(12.,5.4),gridspec_kw=dict(width_ratios=(1.07,1.)))
    a.subplots_adjust(left=.145,right=.98,top=.75,bottom=.199,wspace=.26)
    a.text(.027,.925,"A persistent shape error dominates the cotton check",weight="bold",fontsize=16.)
    a.text(.027,.866,"Measured A3 hanger, slow shake   /   10 free markers   /   541 scored frames   /   0.5–5.0 s   /   no alignment of the score",fontsize=9.8,color="#435d6d")
    ticks=[f'{r["setting"]:2d}    {r["nx"]:2d} × {r["ny"]:2d}    {r["khz"]:2d}'+(" *" if j==0 else "") for j,r in enumerate(z)]
    base=np.zeros(len(z))
    u,v=b
    for j,(k,name) in enumerate(zip(KINDS,("Offset","Amplitude","Covariance"))):
        x=np.array([100.*r[k+"_fraction"] for r in z])
        u.barh(range(len(z)),x,left=base,height=.65,color=COLORS[j],label=name)
        base+=x
    u.set(yticks=range(len(z)),yticklabels=ticks,xlim=(0.,100.),ylim=(8.92,-.75),
          xlabel="Share of unshifted mean square error (%)")
    u.axvline(50.,color="#fff",ls="--",lw=.85)
    u.legend(loc="lower center",fontsize=8.5,ncol=3,frameon=False,columnspacing=1.2,handlelength=1.6)
    u.set_title("A    Setting, grid and integration (kHz)",loc="left",fontsize=11)
    for j,r in enumerate(z[1:5]):
        h=[x for x in shifts if x["id"]==r["id"]]
        v.plot([x["offset_ms"] for x in h],[x["centered_mm"] for x in h],c=COLORS[j],
               lw=1.45,ls=("-","--",":","-.")[j],label=ticks[j+1].strip()[1:].strip())
        v.scatter([r["best_offset_frames"]/120.*1000.],[r["centered_best_mm"]],s=18,c=COLORS[j])
    v.set(xlabel="Prediction offset (ms)",ylabel="Centered error on the interior (mm)",xlim=(-200.,200.))
    v.axvline(0.,color="#657884",ls=":",lw=1.)
    v.legend(frameon=False,ncol=1,fontsize=8.3,loc="upper right")
    v.set_title("B    Timing diagnostic for setting 3",loc="left",fontsize=11)
    a.text(.03,.033,"* CPU. Other rows use CUDA. Each curve uses 493 common reference frames. Positive offsets sample a later prediction. The score uses zero offset.",
           fontsize=8.6,color="#435d6d")
    save(a,"residual")

def report(g):
    all_rows,_,chords=results(g)
    cpu=all_rows[0]
    gpu=all_rows[1:]
    main=gpu[:4]
    assert all(r["setting"]==3 for r in main)
    assert all(r["passed"] and not r["equal_metrics"] for r in all_rows)
    assert low(main,"offset_fraction")>.50 and low(main,"normal_bias_fraction")>.50
    diff=max(abs(r["delta_mm"]) for r in gpu)
    lines=["# F26f · error in the measured cotton motion","",
        "![Error components and timing test](figures/residual.svg)","",
        f'The persistent offset accounts for {low(main,"offset_fraction"):.1%}–{high(main,"offset_fraction"):.1%} of',
        "the squared position error for setting 3 across four",
        "integration and mesh combinations. Its component in",
        f'the horizontal direction perpendicular to the hanger alone',
        f'accounts for {low(main,"normal_bias_fraction"):.1%}–{high(main,"normal_bias_fraction"):.1%}. The lowest row of points contributes',
        f'{low(main,"hem_fraction"):.1%}–{high(main,"hem_fraction"):.1%} of total squared error. These are overlapping',
        "breakdowns of the same error. Check initial shape, edge",
        "curl and how the corners are supported before changing",
        "the controller or fitting a different material.","",
        "## Unchanged score","",
        "Use the first five seconds of the training motion only.",
        "Drive two measured upper corners. Starting at 0.50 s,",
        "compare ten other markers at 120 Hz for 541 frames,",
        "without alignment, retiming or fitting. Keep the [2 mm",
        "startup allowance](footprint.md) for diagnosis. The",
        "previous paired accuracy miss stands. No held-out motion",
        "or mechanical grip is assessed here.","",
        "Data and method credit goes to Franco Coltraro, Júlia",
        "Borràs, Maria Alberich-Carramiñana and Carme Torras,",
        "[Tracking cloth deformation](https://fcoltraro.github.io/projects/dataset/).",
        "These aggregate deviations use the reoriented A3 cotton",
        "[recording](https://doi.org/10.5281/zenodo.14644526),",
        "[CC BY-NC-SA 4.0](https://creativecommons.org/licenses/by-nc-sa/4.0/).",
        "Original trajectories remain local. See [the earlier",
        "transfer test](cotton.md) for generalization failures.","",
        "All eight pass the individual trajectory gates, including",
        "a smaller error than the rigid initial shape predictor",
        f'({main[0]["baseline_mm"]:.4f} mm). The required improvement and',
        "proximity to a potential 3 mm grasp are different tests.",
        "Δ compares each measured error with the uninstrumented",
        "CUDA baseline for the same setting, grid and clock.","",
        "| Device | Setting | Grid | kHz | RMSE (mm) | p95 (mm) | Within 3 mm | Δ (mm) |",
        "|---|---:|---|---:|---:|---:|---:|---:|"]
    for r in all_rows:
        lines.append(f'| {"CPU" if r["solver"]=="cpu" else "CUDA"} | {r["setting"]} | {r["nx"]} × {r["ny"]} | '
                     f'{r["khz"]} | {r["rmse_mm"]:.6f} | {r["p95_mm"]:.3f} | {r["within_3mm"]:.2%} | {r["delta_mm"]:+.6f} |')
    lines+=["",f'CPU and GPU differ by {abs(cpu["rmse_mm"]-main[0]["rmse_mm"]):.6f} mm on the matched small grid.',
        "All seven CUDA reruns have the same input asset digests",
        "and outcomes as F26e. None repeats all measurements",
        f'exactly. Maximum absolute RMSE change is {diff:.6f} mm.',
        "This solver uses floating point parallel accumulation.",
        "Several sources of roundoff are possible. The comparison",
        "does not isolate the cause. The matched CPU run gives",
        f'{cpu["steps_s"]:.0f} steps/s and CUDA gives {main[0]["steps_s"]:.0f} steps/s.',
        "Setup, concurrent work and clocks affect these rates.","",
        "## Partition of mean squared position error","",
        "Move both point sets into the same orthonormal frame",
        "attached to the measured line between supports. Translate",
        "by its midpoint and remove horizontal yaw. Subtract the",
        "initial marker field from both. For each marker and axis,",
        "take the squared difference of time means, the squared",
        "difference of population standard deviations, and twice",
        "the product of those deviations minus twice covariance.",
        "The last component includes motion shape and timing.",
        "Sum over axes and average over markers. Each row column",
        "gives mean squared error within that row. Weights are",
        "0.2 for top, 0.4 for middle and 0.4 for the hem.","",
        "| Same order as above | Offset (%) | Amplitude (%) | Covariance term (%) | Top (mm²) | Middle (mm²) | Hem (mm²) | Best offset (frames) | Centered zero → best (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for r in all_rows:
        lines.append(f'| `{r["id"]}` | {100*r["offset_fraction"]:.2f} | {100*r["amplitude_fraction"]:.2f} | '
                     f'{100*r["covariance_fraction"]:.2f} | {r["top_mm2"]:.3f} | {r["middle_mm2"]:.3f} | {r["hem_mm2"]:.3f} | '
                     f'{r["best_offset_frames"]:+d} | {r["centered_mm"]:.3f} → {r["centered_best_mm"]:.3f} |')
    lines+=["",f'Largest residual after rounding in the ledger is',
        f'{high(all_rows,"saved_closure_mm2"):.7f} mm² against a 0.0001 mm² closure limit.',
        "Only the offset term exceeds half across all four",
        "setting 3 grids. For the timing diagnostic use the same",
        "493 interior measured frames at all shifts. Subtract",
        "the mean of each signal over its selected interval.",
        "A positive offset samples a later simulated frame. A",
        "shallow minimum around 0.09 s cannot establish a timing",
        "delay, and no shift changes the qualification score.","",
        "## Distances between adjacent measured markers","",
        "Signed chord excess over nominal marker spacing on a",
        "283 × 412.5 mm rest rectangle. Chords can shorten as",
        "fabric bends. Placement error and marker standoff can",
        "also affect lengths. No strain value follows directly.","",
        "| Direction | Initial range | Range after 0.5 s | Mean after 0.5 s |","|---|---:|---:|---:|"]
    for p in chords:
        lines.append(f'| {p["axis"].title()} | {p["start_min"]:+.3%} to {p["start_max"]:+.3%} | '
                     f'{p["later_min"]:+.3%} to {p["later_max"]:+.3%} | {p["later_mean"]:+.3%} |')
    lines+=["","A useful bench comparison would first measure the same",
        "marked specimen flat without pulling, then suspended",
        "motionless from both corners with known clip width.",
        "Compare both face orientations. This separates a repeatable",
        "curl from a motion-dependent oscillation. Record the",
        "unloaded marker spacing before using any chord as a",
        "material dimension.","",
        "[Aggregate results](residual.csv) · [timing](residualshift.csv) ·",
        "[chords](residualchord.csv) · `python -m scripts.residual_report`.","",
        *device_report(g["errordrive"]),*sources({k:g[k] for k in ("errorcpu","errordrive")}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        for k,v in zip(("residual","residualshift","residualchord"),results(g),strict=True):
            write_table(E/(k+".csv"),v)
        style()
        plot(g)
        (E/"residual.md").write_text(report(g))
