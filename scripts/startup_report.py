"""F26c. Preserve numerical stops beside successful motion comparisons."""
import numpy as np
from robot.storage import Budget
from scripts import startup_trials as design
from scripts.cotton_report import measured
from scripts.cloth_report import E,groups,write_table,style,save,plt,COLORS,sources,device_report
from scripts.drive_sample import high,low

INPUTS="hangwide hanginit initcpu initfine"
LABELS=("17 × 25, 24 kHz","33 × 49, 48 kHz","33 × 49, 96 kHz","65 × 97, 96 kHz")


def results(g):
    groupspec={"hanginit":list(design.cases()),"initcpu":list(design.inputs(3,design.GRIDS[1],"cpu")),
               "initfine":list(design.inputs(3,(65,97,96000)))}
    rows=[]
    for n,scenario in groupspec.items():
        for r,c in zip(g[n],scenario,strict=True):
            assert r["initial"]==c
            src=g["hangwide"][c["setting"]]
            assert c==dict(src["initial"],device=c["device"],mesh=c["mesh"],dt=c["dt"],
                           initial_state=c["initial_state"],setting=c["setting"])
            m=r["metrics"]
            s=m["startup"]
            assert s["mode"]==c["initial_state"]
            assert s["valid"] and s["anchor_um"]<=1. and s["projection"]>0. and s["adjacent"]>0.
            assert s["final_mJ"]<=s["initial_mJ"] and abs(s["final_mJ"]-s["membrane_mJ"]-s["hinge_mJ"])<2.e-6
            assert s["nonfinite_step"] is None and not s["overflow"]
            assert s["driver_m_s"]<=s["measured_drive_m_s"]+.00001
            if s["mode"]=="fit":
                assert s["iterations"]==1500 and s["status"]==1
            else:
                assert s["iterations"]==0 and s["shift_mm"]==0. and s["status"] is None
            step=s["speed_step"]
            failed=step is not None
            assert failed==(s["early_m_s"]>=10.)
            assert r["events"]==(["solver","initial_speed","clock"] if failed else [])
            assert m["duration_s"]==(.05 if failed else 5.)
            if failed:
                assert step*c["dt"]<.05 and "rmse_mm" not in m and "nonfinite" not in m
            else:
                assert m["frames"]==541 and m["free_points"]==10 and m["travel_mm"]<4.5
            data=measured(r)
            data.update(source=src["id"],setting=c["setting"],case=r["case"],
                        index=3 if n=="initfine" else design.GRIDS.index((*c["mesh"],round(1/c["dt"]))),
                        guard_ms=None if step is None else step*c["dt"]*1000,
                        baseline_events=" ".join(src["events"]),earlier_mm=src["metrics"].get("rmse_mm"),**s)
            rows.append(data)
    for first,second in zip(rows[::2],rows[1::2],strict=True):
        assert first["mode"]=="bilinear" and second["mode"]=="fit"
        for k in ("index","setting","device","initial_mJ","measured_drive_m_s","trial","skin_mm"):
            assert first[k]==second[k]
    for home,local in zip(g["hanginit"][8:10],g["initcpu"],strict=True):
        assert home["assets_sha256"]==local["assets_sha256"]
        assert home["initial"]==dict(local["initial"],device="cuda:0")
        assert home["events"]==local["events"]
    return rows


def plot(g):
    z=[r for r in results(g) if r["device"]=="cuda:0"]
    fig,axes=plt.subplots(2,2,figsize=(12.2,7.4))
    fig.subplots_adjust(left=.084,right=.975,top=.832,bottom=.14,hspace=.36,wspace=.24)
    fig.text(.04,.944,"Less stored energy still permits a startup speed abort",weight="bold",fontsize=16.8)
    fig.text(.04,.891,"Measured slow shake    /    first 5 seconds    /    separate comparisons by grid and material setting",fontsize=10.,color="#3c5661")
    labels=[f'{r["setting"]}' for r in z[::2]]
    x=np.arange(len(labels))
    for j,(ax,key,label) in enumerate(zip(axes.flat,("final_mJ","initial_strain","early_m_s","rmse_mm"),
            ("Stored elastic energy (mJ)","Initial peak edge strain (%)","First 50 ms, peak speed (m/s)","Free marker RMS after 0.5 s (mm)"))):
        for cut in (3.5,7.5,11.5):
            ax.axvline(cut,ls=":",lw=.8,c="#7b8e9a")
        for phase in range(2):
            series=z[phase::2]
            values=np.array([np.nan if r[key] is None else r[key] for r in series])
            if key=="initial_strain":
                values*=100
            ax.scatter(x-.14+.28*phase,values,s=40,marker=("o","^")[phase],color=COLORS[phase],
                       label=("Bilinear","Fitted")[phase],zorder=4)
            if j==3:
                for i,r in enumerate(series):
                    if r[key] is None:
                        ax.plot(i-.14+.28*phase,13.91,marker="x",color=COLORS[phase],markersize=6.5)
        ax.set_xticks(x,labels)
        ax.set_xlim(-.64,12.64)
        ax.set_title(chr(65+j)+"    "+label,loc="left",fontsize=11.)
        if j<2:
            ax.set_ylim(bottom=0.)
        if j==2:
            ax.axhline(10.,color="#934d39",ls="--",lw=1.)
            ax.set_ylim(0,24.)
        if j==3:
            ax.set_ylim(13.83,14.47)
        if j==0:
            ax.legend(loc="center right",ncol=2,fontsize=8.,framealpha=.92)
        if j>=2:
            ax.set_xlabel("Material setting")
    fig.text(.05,.05,"Groups left to right    /    "+"    /    ".join(LABELS),fontsize=9.)
    fig.text(.05,.019,"Dashed line marks the speed guard. Crosses on the last panel are unscored aborts. The finest grid uses setting 3 only.",fontsize=9.,color="#3c5661")
    save(fig,"startup")


def report(g):
    rows=results(g)
    scored=[r for r in rows if r["observed"]]
    stopped=[r for r in rows if not r["observed"]]
    assert len(stopped)==14 and all(r["passed"] for r in scored)
    assert all(a["initial_strain"]<b["initial_strain"] for a,b in zip(rows[::2],rows[1::2],strict=True))
    paired=list(zip(rows[:24:2],rows[1:24:2],strict=True))
    assert sum(not a["passed"] and b["passed"] for a,b in paired)==6
    assert sum(a["passed"] and not b["passed"] for a,b in paired)==2
    assert sum(b["early_m_s"]<a["early_m_s"] for a,b in paired)==10
    lines=["# F26c · initial shape and speed limits on a measured cotton motion","",
        "![Paired speed, strain and errors](figures/startup.svg)","",
        "Fitting the first shape reduces total energy but increases the",
        "largest local strain in every pair. On the 12 main CUDA pairs it",
        "reduces peak speed in ten, clears six aborted motions and introduces",
        "two new aborts. The finest fitted mesh stops at step 2. Treat the",
        "geometry reconstruction as an open problem.","",
        "Repeat the five-second training prefix of the A3 slow hanger shake",
        "from [Coltraro and colleagues](https://fcoltraro.github.io/projects/dataset/).",
        "Use the [prior setup, attribution and terms](cotton.md), with",
        "both supported corners driven at the measured coordinates. For",
        "each fit, fix all 12 markers only during reconstruction. The",
        "remaining ten markers become free in the simulation. Exclude",
        "0.5 s from marker error, and retain the entire interval for guards.",
        "There are no new held-out measurements here.","",
        "## Compare initial states","",
        "Each row gives bilinear interpolation followed by the fit using",
        "first-frame strain and hinge energy. The speed column uses free",
        "nodes through 50 ms, including rejected proposals. A stop has",
        "no marker error. Step numbers begin at zero. The observer checks",
        "the exact first offending step. The host polls every 50 ms.","",
        "| Grid, clock | Setting | Energy (mJ) | Strain (%) | Speed (m/s) | Stop step | RMS (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for a,b in zip(rows[::2],rows[1::2],strict=True):
        name=LABELS[a["index"]]+(" CPU" if a["device"]=="cpu" else "")
        def pair(key,digits=2,scale=1.):
            return " / ".join(f"{r[key]*scale:.{digits}f}" if r[key] is not None else "—" for r in (a,b))
        lines.append(f'| {name} | {a["setting"]} | {pair("final_mJ")} | {pair("initial_strain",2,100.)} | '
                     f'{pair("early_m_s",3)} | {pair("speed_step",0)} | {pair("rmse_mm",3)} |')
    fit=rows[1::2]
    lines+=["","All 14 fitted shapes meet the ordering, energy and anchor checks.",
        "All 14 optimizations reach 1,500 iterations. None demonstrates",
        f'convergence. Unconstrained residuals reach {high(fit,"residual_N"):.5f} N,',
        f'displacement from interpolation {high(fit,"shift_mm"):.3f} mm.',
        f'The minimum projected normal is {low(fit,"projection"):.3f} and the',
        f'minimum adjacent-normal dot product is {low(fit,"adjacent"):.3f}.',
        "Saved anchor displacement rounds to zero. The residual excludes",
        "the reactions at the ten temporary anchors that are released.",
        "Fitting exact targets at a shrinking physical support area can",
        "concentrate strain. Measure those forces and local masses separately.",
        "Changing measurement support or allowing marker error requires",
        "another controlled experiment.","",
        "All 14 stops are finite proposals reaching the 10 m/s guard.",
        "There are no observed arithmetic or accumulation errors.",
        f'The first rejected steps range from {low(stopped,"guard_ms"):.4f} to',
        f'{high(stopped,"guard_ms"):.4f} ms. The measured driver reaches only',
        f'{high(rows,"measured_drive_m_s"):.4f} m/s. Keep earlier scores and',
        "generic solver flags as recorded. All four repeated coarse controls",
        "match the earlier pass decisions. The two completed repetitions",
        "differ slightly in marker errors at stored precision.","",
        "## Accuracy of completed starts","",
        "The 14 complete simulations each score 541 frames. The ranges",
        "below exclude the 14 speed aborts. They mix grids and a CPU",
        "repeat of the same motion. Treat them as sensitivity bounds.","",
        "| Quantity | Minimum | Maximum |","|---|---:|---:|"]
    for key,title in (("rmse_mm","Marker RMS (mm)"),("p95_mm","95th percentile (mm)"),
            ("worst_mm","Largest error (mm)"),("within_3mm","Fraction within 3 mm"),
            ("driver_mean_weight_N","Mean total vertical reaction (N)"),
            ("driver_frame_peak_N","Largest single support frame mean vector norm (N)"),
            ("driver_peak_N","Single support peak (N)"),("strain","Peak absolute strain"),
            ("travel_mm","Travel in search window (mm)"),("vf_N","Vertex–face load (N)"),
            ("ee_N","Edge–edge load (N)")):
        lines.append(f'| {title} | {low(scored,key):.4f} | {high(scored,key):.4f} |')
    a,b=rows[8:10]
    c,d=rows[24:26]
    assert a["speed_step"]==c["speed_step"] and a["speed_step"]==233
    assert all(rows[i]["passed"]==(not rows[i]["baseline_events"]) for i in (0,2,4,6))
    lines+=["","Completed runs stay within the 4.5 mm search margin. The 15 mm",
        "RMS and 30 mm tail gates admit errors far larger than local",
        "cloth contact tolerances. No material validation for picking or",
        "separation follows from this training motion.","",
        "## Matched compute controls","",
        "The CPU controls use identical asset hashes and settings except",
        "for device. Both bilinear starts trigger at step 233. For the",
        f'completed pair, CUDA obtains {b["steps_s"]:.0f} steps/s and CPU',
        f'{d["steps_s"]:.0f} steps/s, a {b["steps_s"]/d["steps_s"]:.1f}× ratio for these two runs.',
        f'The RMS errors differ by {abs(b["rmse_mm"]-d["rmse_mm"]):.4f} mm.',
        "These are synchronized time measurements under concurrent load,",
        "with setup kept separate. The [table](startup.csv) includes",
        "timing, load and guard fields. Regenerate with",
        "`python -m scripts.startup_report`.","",
        *device_report(g["hanginit"]+g["initfine"]),"",
        *sources({k:g[k] for k in ("hanginit","initcpu","initfine")}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        g=groups(INPUTS)
        write_table(E/"startup.csv",results(g))
        style()
        plot(g)
        (E/"startup.md").write_text(report(g))
