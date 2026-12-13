"""F36a. Isolate the opening axis. Check clocks using position enclosures."""
import numpy as np
from robot.storage import Budget
from scripts.cloth_report import groups,write_table,style,E,save,plt,COLORS,sources,perf,device_report

INPUTS="rackcpu rackcuda"


def bench(r):
    c=r["initial"]
    m=r["metrics"]
    rate=round(1/c["dt"])
    assert m["observations"]==2*rate
    out=dict(id=r["id"],device=c["device"],pulse_N=c["pulse"],motor=c["series"]["plant"].upper(),
             hz=rate,events=" ".join(r["events"]),position_mm=m["position_mm"],at_ms=m["at_ms"],
             native_s=r["performance"]["native_s"],**perf(r))
    for method in ("native","warp"):
        d=m[method]
        drive=m[method+"_drive"]
        out[method+"_flags"]=" ".join(m[method+"_flags"])
        for key in ("touch_ms","last_ms","seat_N","max_N","final_mm","close_mm","shaft_peak","slide_peak"):
            out[method+"_"+key]=d[key]
        for key in ("rms_Nm","peak_Nm","peak_N","curve","deflection_mm","work_J"):
            out[method+"_"+key]=drive[key]
    return out


def envelope(a,b):
    """Bound displacement between 10 ms samples using both slide speed maxima.

    Both traces are pre-step. After 1.99 s the common interval to the
    last shared observation is shorter than 10 ms. At its right end
    align the two staggered last positions with one larger time step.
    """
    error=np.max(np.abs(np.array(a["position_mm"])-np.array(b["position_mm"])))
    speed=max(a["slide_peak"],b["slide_peak"])+1.e-6
    end=abs(a["final_mm"]-b["final_mm"])+.00025*speed
    high=max(error,end)+1.e-6+.005*(a["slide_peak"]+b["slide_peak"]+2.e-6)
    return error,high


def contrast(r,s,method):
    assert (r["initial"]["pulse"],r["initial"]["series"])==(s["initial"]["pulse"],s["initial"]["series"])
    r0,s0=bench(r),bench(s)
    a,b=r["metrics"][method],s["metrics"][method]
    err,upper=envelope(a,b)
    issues=[]
    for k,delta in (("touch_ms",10.),("last_ms",10.),("shaft_peak",2.),("slide_peak",2.),
                    ("seat_N",max(.25,.1*abs(a["seat_N"])))):
        if a[k] is None or b[k] is None or abs(a[k]-b[k])>delta:
            issues.append(k)
    if upper>.5:
        issues.append("position_unresolved")
    if min(a["final_mm"],b["final_mm"])<=3. or min(a["seat_N"],b["seat_N"])<=0.:
        issues.append("contact")
    return dict(first=r["id"],second=s["id"],solver=method,device1=r0["device"],device2=s0["device"],
                motor=r0["motor"],request_N=r0["pulse_N"],hz1=r0["hz"],hz2=s0["hz"],
                sampled_mm=err,enclosure_mm=upper,delta_N=b["seat_N"]-a["seat_N"],
                touch_ms=b["touch_ms"]-a["touch_ms"],leave_ms=b["last_ms"]-a["last_ms"],
                shaft_mm_s=b["shaft_peak"]-a["shaft_peak"],slide_mm_s=b["slide_peak"]-a["slide_peak"],
                issues=" ".join(issues))


def results(g):
    a,b=(g[k] for k in INPUTS.split())
    assert len(a)==len(b)==12
    rows=[bench(r) for r in a+b]
    assert {(r["motor"],r["pulse_N"],r["hz"],r["device"]) for r in rows}=={
        (k,f,h,d) for k in ("M1","M6") for f in (2.3,20.) for h in (4000,8000,48000) for d in ("cpu","cuda:0")}
    for r,s in zip(a,b,strict=True):
        assert r["assets_sha256"]==s["assets_sha256"]
        assert dict(r["initial"],device="cuda:0")==s["initial"]
        assert r["metrics"]["native"]==s["metrics"]["native"]
    pairs=[contrast(r,s,"warp") for r,s in zip(a,b,strict=True)]
    for g0,method in ((a,"native"),(a,"warp"),(b,"warp")):
        for j in range(8):
            pairs.append(contrast(g0[j],g0[j+4],method))
    return rows,pairs


def plot(g):
    rows,_=results(g)
    sel=rows[12:]
    fig,(a,b,d)=plt.subplots(1,3,figsize=(13.65,5.45),gridspec_kw=dict(width_ratios=[1.23,1.,1.03]))
    fig.subplots_adjust(left=.066,right=.974,bottom=.215,top=.745,wspace=.36)
    fig.suptitle("The drive reaches the same stop with different motor effort",x=.033,y=.96,
                 weight="bold",size=18,ha="left")
    fig.text(.035,.847,"Two opposed slides on a spring stop    /    Native MuJoCo 4.1.0 and a sampled Warp drive    /    No cloth or arm on this bench")
    a.set(title="M6 at 20 N   /   48 kHz",xlabel="Time from opening request (ms)",ylabel="One slide (mm)")
    for tag,col,symbol in (("native",COLORS[0],"s"),("warp",COLORS[1],"o")):
        m=g["rackcuda"][-1]["metrics"][tag]
        a.plot(np.arange(200)*10-1300,m["position_mm"],color=col,marker=symbol,ms=4,mfc="white",
               label="Native CPU" if tag=="native" else "Warp CUDA")
        a.axvline(m["last_ms"]-1300,color=col,lw=.9,ls="--")
    a.axhline(3,color="#889ea8",lw=1.)
    a.set(xlim=(-16,218),ylim=(2.19,4.3))
    a.legend(frameon=False,loc="upper left")
    for k,r in enumerate(sel[-4:]):
        c=COLORS[2] if r["motor"]=="M6" else COLORS[0]
        label=f"{r['motor']}   /   {r['pulse_N']:g} N"
        b.plot([4,8,48],[sel[k+4*j]["position_mm"] for j in range(3)],"o-" if r["pulse_N"]==20 else "s--",
               color=c,label=label,ms=5)
        d.plot([k-.14,k+.14],[r["native_rms_Nm"],r["warp_rms_Nm"]],c="#91a1a5")
        for j,tag in enumerate(("native","warp")):
            d.plot(k+(-.14,.14)[j],r[tag+"_rms_Nm"],"so"[j],color=COLORS[j],ms=7)
    b.set(title="Maximum slide discrepancy",xlabel="Step rate (kHz)",ylabel="Difference (mm)",
          xticks=[4,8,48],ylim=(0,.12))
    b.legend(loc="center right",frameon=False,fontsize=8)
    d.set(title="RMS torque   /   48 kHz",ylabel="Torque (N m)",ylim=(.30,.465))
    d.set_xticks(range(4),[f"{r['motor']}\n{r['pulse_N']:g} N" for r in sel[-4:]])
    fig.text(.036,.06,"Vertical dashes mark last contact. Middle panel shows all integration steps. Right panel uses the same CPU squares and CUDA circles as the release plot.",fontsize=9.25)
    save(fig,"shaft")


def report(g):
    rows,checks=results(g)
    write_table(E/"shaft.csv",rows)
    write_table(E/"shaft_checks.csv",checks)
    plot(g)
    cpu=rows[:12]
    gpu=rows[12:]
    assert all(not r["events"] and not r["native_flags"] and not r["warp_flags"] for r in rows)
    assert all(not p["issues"] for p in checks)
    lines=["# Opposed rack on a bench stop","",
        "[Measurements](shaft.csv) · [36 device and step comparisons](shaft_checks.csv) · [Drive design](../design/transmission.md)","",
        "![Shaft results](figures/shaft.svg)","",
        "## F36a · can we use the sampled drive on cloth?","",
        "The 109 g slide, rotor, sampled command and staged coupling",
        "pass the registered comparison for both M1 and M6. Native",
        "MuJoCo and Warp agree in 12/12 settings on each device.",
        "Every run touched and then left the 3 mm elastic stop.",
        "All speed, stroke, torque-speed, spring and duty checks passed.",
        f"The largest per-side difference across all integration samples was {max(x['position_mm'] for x in rows):.4f} mm.",
        "A 20 N request on M6 still has appreciable RMS torque error.",
        "Use the larger of both estimates for initial thermal screening.",
        "The simulation has no physical calibration for that current.",
        "At a nominal 2.3 N request even the mean seated load exceeds",
        "3 N. Do not substitute commanded force for contact force.","",
        "Both columns in each metric are native CPU / Warp CUDA.",
        "Last contact is relative to the 1.30 s opening request.",
        "Touch uses the absolute trial clock. Seat is the mean from",
        "1.10 to 1.30 s. All positions refer to one slide.","",
        "| Rate kHz | Plant | Request N | Touch ms | Last ms | Seat N | Slide mm/s | Shaft mm/s | RMS N m |",
        "|---:|---|---:|---:|---:|---:|---:|---:|---:|"]
    for r in gpu:
        def twin(k,n=2,offset=0.):
            return " / ".join(f"{r[p+'_'+k]-offset:.{n}f}" for p in ("native","warp"))
        lines+=[f"| {r['hz']/1000:g} | {r['motor']} | {r['pulse_N']:g} | {twin('touch_ms')} | "
                f"{twin('last_ms',2,1300.)} | {twin('seat_N')} | {twin('slide_peak')} | "
                f"{twin('shaft_peak')} | {twin('rms_Nm',3)} |"]
    lines+=["","## Independent step and device checks","",
        "The CPU and GPU batches repeat exactly the same native",
        "history at recorded precision. Use native once for time-step",
        "comparisons. Test each Warp device separately. Each of the",
        "three solvers agrees on all four cases at each refinement.",
        "All 12 Warp device comparisons meet the same limits.","",
        "For cross-run differences we retained 100 Hz positions and",
        "the last pre-step position. The maximum recorded speed bounds",
        "motion between samples on these scalar slide axes. Every",
        "shared time through the last common sample lies within 5 ms",
        "of a recorded endpoint. Inflate each absolute position",
        "difference by 5 ms times the sum of the two speed maxima,",
        "plus 0.000001 mm for position rounding. Include speed rounding",
        "and allow a full 0.25 ms for the staggered last pre-step times.",
        "This bounds the difference between the two linearly interpolated",
        "integration histories. It makes no assumption of smooth contact.","",
        "| Comparison | Pairs | Sampled max mm | Upper bound mm | Max speed Δ mm/s | Max release Δ ms |",
        "|---|---:|---:|---:|---:|---:|"]
    for label,subset in (("Warp devices",checks[:12]),("Native step",checks[12:20]),
                         ("Warp CPU step",checks[20:28]),("Warp CUDA step",checks[28:])):
        lines.append(f"| {label} | {len(subset)} | {max(p['sampled_mm'] for p in subset):.7f} | "
                     f"{max(p['enclosure_mm'] for p in subset):.3f} | "
                     f"{max(max(abs(p['shaft_mm_s']),abs(p['slide_mm_s'])) for p in subset):.4f} | "
                     f"{max(abs(p['leave_ms']) for p in subset):.4f} |")
    lines+=["","## Throughput on this workload","",
        "Warp's single serial trajectory is substantially faster on",
        "the CPU. GPU work becomes useful on parallel cloth elements.",
        "Warp timing follows an untimed warm-up launch and excludes",
        "setup and trace download. Native time includes model setup,",
        "Python stepping and the drive observer. The rates below are",
        "medians. Do not use them to infer a general engine speedup.","",
        "| Rate kHz | Native steps/s | Warp CPU steps/s | Warp CUDA steps/s |",
        "|---:|---:|---:|---:|"]
    for k in (4000,8000,48000):
        rates=lambda rows:[r for r in rows if r["hz"]==k]
        lines+=[f"| {k/1000:g} | {np.median([2*k/r['native_s'] for r in rates(cpu)+rates(gpu)]):,.0f} | "
                f"{np.median([r['steps_s'] for r in rates(cpu)]):,.0f} | {np.median([r['steps_s'] for r in rates(gpu)]):,.0f} |"]
    lines+=["",*device_report(g["rackcuda"]),"","Brief kernels have few utilization samples. Rebuild with",
            "`python -m scripts.shaft_report`. Compare the drive with an",
            "unconstrained article separately.","",*sources(g)]
    (E/"shaft.md").write_text("\n".join(lines)+"\n")


if __name__=="__main__":
    with Budget().reserve(12_000_000):
        style()
        report(groups(INPUTS))
