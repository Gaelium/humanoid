"""F26e. Estimate startup changes separately from real-motion error."""
import numpy as np
from robot.storage import Budget
from scripts import footprint
from scripts.cloth_report import E,plt,groups,sources,style,COLORS,save,write_table,device_report
from scripts.marker_load_report import describe
from scripts.cotton_report import measured

NEW="footprint footmotion footcpu"
INPUTS=NEW+" markerload hanginit initfine initcpu"
PAIRS=[(0,0)]+footprint.PAIRS


def fits(g):
    selected=footprint.choices(g)
    assert selected==[(0,2)]
    rows=[]
    for i,r in enumerate(g["markerload"][1::2]+g["footprint"]):
        width,radius=PAIRS[i//9]
        item=describe(r)
        assert r["initial"].get("sigma_mm",0)==width
        assert r["initial"].get("bound_mm",0)==radius
        if i>=9:
            assert item["observation_um"]<=1000.*radius+1. and item["corner_um"]<=1.
        assert item["iterations"]==1500 and item["status"]==1
        rows.append(dict(id=r["id"],sigma_mm=width,radius_mm=radius,selected=(width,radius) in selected,
                         **{k:item.get(k) for k in ("nx","ny","setting","khz","valid","status","iterations",
                           "corner_um","anchor_um","observation_um","patch_min","patch_max","free_speed",
                           "strain","released_max_force_N","released_force_N","other_max_force_N","limiting",
                           "residual_N","projected_N","mass_g","events")}))
    assert len(rows)==72
    return rows


def motions(g):
    picked=footprint.choices(g)
    ref=g["hanginit"][1::2]+g["initfine"][1::2]+g["initcpu"][1::2]
    test=g["footmotion"]+g["footcpu"]
    inputs=list(footprint.motions(picked))+list(footprint.motions(picked,True))
    assert len(ref)==len(test)==len(inputs)==14
    z=[]
    for r,c,prior in zip(test,inputs,ref,strict=True):
        assert r["initial"]==c==footprint.revised(prior["initial"],picked[0])
        row=measured(r)
        base=measured(prior)
        m=r["metrics"]
        p=m["startup"]
        assert not r["events"] and m["frames"]==541 and p["valid"]
        assert p["early_m_s"]<10 and p["speed_step"] is None and p["nonfinite_step"] is None
        same=[s for s in g["footprint"] if s["assets_sha256"]==r["assets_sha256"]
              and s["initial"]["setting"]==c["setting"]]
        assert len(same)==1
        s=same[0]
        assert all(p[k]==v for k,v in s["metrics"]["startup"].items())
        assert abs(m["initial_strain"]-s["metrics"]["strain"])<=2.e-6
        row.update(setting=c["setting"],static=s["id"],prior=prior["id"],original=base["events"],
                   exact_mm=base["rmse_mm"],exact_peak_N=base["driver_peak_N"],
                   exact_frame_N=base["driver_frame_peak_N"],
                   exact_start_m_s=prior["metrics"]["startup"]["early_m_s"],
                   early_m_s=p["early_m_s"],weight_N=s["metrics"]["mass_g"]*.00981,
                   delta_mm=row["rmse_mm"]-base["rmse_mm"] if base["observed"] else None)
        z.append(row)
    return z


def plot(g):
    z=fits(g)
    fig,panels=plt.subplots(2,2,figsize=(11.8,7.5))
    fig.subplots_adjust(left=.079,right=.968,bottom=.133,top=.795,wspace=.20,hspace=.43)
    fig.text(.031,.935,"Which starting shapes can be released?",weight="bold",fontsize=16.)
    fig.text(.031,.878,"Cotton training motion    /    nine material and mesh inputs per method    /    lines connect the worst values",
             fontsize=9.8,color="#455d6b")
    for j,(ax,key,label,scale) in enumerate(zip(panels.flat,
            ("free_speed","strain","anchor_um","released_max_force_N"),
            ("Estimated first speed (m/s)","Peak edge strain (%)","Actual marker shift (mm)",
             "Largest force on a released node (N)"),(1,100,.001,1),strict=True)):
        for i,name in enumerate(("Point","9 mm Gaussian")):
            rows=z[i*36:(i+1)*36]
            x=np.arange(4)+(-.052 if not i else .052)
            y=scale*np.array([r[key] for r in rows]).reshape(4,9)
            ax.plot(x,y,marker="o^"[i],alpha=.24,c=COLORS[i],ls="",markersize=4)
            ax.plot(x,y.max(axis=1),marker="o^"[i],lw=1.55,c=COLORS[i],label=name)
        ax.set_title("ABCD"[j]+"    "+label,loc="left",fontsize=11.)
        ax.set(xticks=range(4),xticklabels=["0","0.25","1","2"],xlim=(-.26,3.28),ylim=(0,None))
        if j==0:
            ax.legend(frameon=False,loc="upper right",fontsize=8.8)
        if key=="anchor_um":
            ax.axhline(2.001,lw=1,c="#566575",ls="--")
            ax.text(.02,2.32,"Individual limit",color="#374858",fontsize=8.5)
        if j>=2:
            ax.set_xlabel("Allowed observation shift (mm)")
    fig.text(.031,.02,"Point at zero is the original fit. The Gaussian limits a weighted displacement. The marker itself can move farther.",
             fontsize=9.,color="#455d6b")
    save(fig,"footprint")


def report(g):
    s=fits(g)
    z=motions(g)
    u=[r for r in z[:-1] if r["delta_mm"] is not None]
    assert len(u)==8
    mean=lambda k:np.mean([r[k] for r in u])
    assert mean("delta_mm")>0.
    old=s[:9]
    pick=[r for r in s if r["selected"]]
    def pair(k,scale=1.):
        return " to ".join(f"{scale*max(r[k] for r in rows):.3f}" for rows in (old,pick))
    fine,host,dev=z[12],z[-1],z[4]
    ends=g["footmotion"][12]["metrics"]["errors_by_marker_mm"][-4:]
    dt=max(abs(a["driver_peak_N"]-b["driver_peak_N"]) for a,b in zip(z[4:8],z[8:12],strict=True))
    level=[z[j] for j in (0,4,8,12)]
    low=min(r["driver_peak_N"] for r in level)
    high=max(r["driver_peak_N"] for r in level)
    lines=["# F26e · releasing uncertain cloth measurements","",
        "![Sensitivity of startup to measurement model](figures/footprint.svg)","",
        "## Decision on the measured motion","",
        "The 2 mm point allowance recovers the five aborted motions.",
        "It misses the paired accuracy requirement. Over the eight",
        "GPU trajectories completed by both initializations the mean",
        f'of free-marker RMSEs changes from {mean("exact_mm"):.6f} to {mean("rmse_mm"):.6f} mm',
        f'({mean("delta_mm"):+.6f} mm). {sum(r["delta_mm"]<0 for r in u)}/8 improve. The difference is small',
        "compared with the change across devices. The rule was no",
        "worsening. Keep this initialization for diagnostics only.",
        "Do not refit material parameters on this result.","",
        "## Static selection","",
        "All 63 changes pass the static checks. All 72 optimizations",
        "including the [exact controls](marker_load.md) reach the 1,500 iteration",
        "cap. Convergence remains unresolved. The prescribed corners",
        "stay exact. Bounds on the free observations apply only at",
        "frame zero. Each component can move by at most the stated",
        "radius divided by √3. These radii are sensitivity assumptions.",
        "The 9 mm Gaussian controls weighted displacements near each",
        "marker. All four Gaussian methods exceed the 2.001 mm limit",
        "on an individual marker in at least one fit.","",
        f'From the exact fit to the 2 mm point bound, the worst',
        f'first-step speed estimate goes from {pair("free_speed")} m/s, peak strain',
        f'from {pair("strain",100)}% and force on a released marker from',
        f'{pair("released_max_force_N")} N. That force is the maximum magnitude',
        "over all ten released nodes including gravity. It is distinct",
        "from the force at the node of maximum acceleration.","",
        "| Observation | Bound (mm) | Max point shift (mm) | Speed (m/s) | Strain (%) | Largest force (N) |",
        "|---|---:|---:|---:|---:|---:|"]
    for i,(width,radius) in enumerate(PAIRS):
        top=lambda k:max(d[k] for d in s[i*9:i*9+9])
        name="Point" if not width else "Gaussian"
        lines.append(f'| {name} | {radius} | {top("anchor_um")/1000:.3f} | {top("free_speed"):.3f} | '+
                     f'{100*top("strain"):.3f} | {top("released_max_force_N"):.3f} |')
    lines+=["","## Five seconds with unchanged time and material","",
        "Each initialization hash and common shape check matches a CPU",
        "force estimate. All 13 GPU and one CPU runs finish. Score the",
        "same ten free markers over 541 frames at 120 Hz, after 0.5 s.",
        "A dash marks an earlier speed stop. Report the maximum speed",
        "among free proposals in the first 50 ms and peak reaction",
        "at either driven corner, instantaneous and frame averaged.","",
        "| Device | Grid | kHz | Setting | Exact RMSE (mm) | New RMSE (mm) | Startup (m/s) | Peak (N) | Frame (N) |",
        "|---|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in z:
        a=f'{r["exact_mm"]:.4f}' if r["exact_mm"] is not None else "—"
        lines.append(f'| {r["device"]} | {r["grid"]} | {r["Hz"]//1000} | {r["setting"]} | {a} | '+
                     f'{r["rmse_mm"]:.4f} | {r["early_m_s"]:.3f} | {r["driver_peak_N"]:.4f} | '+
                     f'{r["driver_frame_peak_N"]:.4f} |')
    lines+=["",
        f'The mean vertical reaction summed over the corners is within',
        f'{1000*max(abs(r["weight_N"]-r["driver_mean_weight_N"]) for r in z):.3f} mN of nominal weight ({fine["weight_N"]:.5f} N). Setting 3 GPU',
        f'peaks range from {low:.4f} to {high:.4f} N. Halving the time step alone',
        f'on the middle grid changes peak reaction by up to {dt:.4f} N across',
        "settings. There are no measured corner loads here. Average",
        "weight balance cannot establish peak force convergence.","",
        f'The finest mesh reaches {fine["rmse_mm"]:.3f} mm overall against {fine["baseline_mm"]:.3f} mm',
        f'for the rigid motion. Just {100*fine["within_3mm"]:.2f}% of point samples fall within',
        "3 mm. The four hem RMSEs in order are "+
        ", ".join(f"{x:.2f}" for x in ends)+" mm.",
        "Separate offset, amplitude and timing before another fit.","",
        f'On the 33 × 49 comparison GPU runs at {dev["steps_s"]:,.0f} steps/s',
        f'and CPU at {host["steps_s"]:,.1f} ({dev["steps_s"]/host["steps_s"]:.1f}×). RMSE differs by',
        f'{abs(dev["rmse_mm"]-host["rmse_mm"]):.5f} mm and peak force by {abs(dev["driver_peak_N"]-host["driver_peak_N"]):.4f} N.',
        f'The fine GPU rate is {fine["steps_s"]:,.0f} steps/s. No robot grasp,',
        "held-out clip or household cloth qualification is involved.","",
        "[72 starts](footprint.csv) · [14 motion pairs](footmotion.csv) ·",
        "[Cotton source and license](cotton.md). Measured trajectories",
        "stay local. Rebuild with `python -m scripts.footprint_report`.","",
        *device_report(g["footmotion"]),*sources({k:g[k] for k in NEW.split()}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        data=groups(INPUTS)
        write_table(E/"footprint.csv",fits(data))
        write_table(E/"footmotion.csv",motions(data))
        style()
        plot(data)
        (E/"footprint.md").write_text(report(data))
