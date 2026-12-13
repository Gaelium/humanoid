"""F38u,w,x. Detect inactive inputs, then change them in the registration path."""
import numpy as np

from robot.storage import Budget
from scripts import switch_corners,switch_ref,switch_auto,park_report,release_grid as rg
from scripts.cloth_report import groups,write_table,save,sources,plt,style,COLORS,E
from scripts.drive_sample import high,low

INPUTS="switchcorners switchref switchauto"
MARKS=(-.4,.4)


def extract(r):
    c,m=r["initial"],r["metrics"]
    z=rg.observe(r)|park_report.audit(r)|rg.trigger_report.test_trace(r,rg.LAWS)
    error=round((c["marked_diameter"]-c["diameter"])*1000,5)
    assert error in MARKS and r["outcome"]=="pass" and not r["events"]
    assert not r["interventions"] and not r["retries"]
    assert m["trigger_fraction"]==1 and m["trigger_end_mm"]==0.
    assert (r["mode"]=="A")==("estimated" in m)
    estimate=m.get("estimated",(None,)*3)
    extra={k:m.get(k) for k in ("trigger_max_mm","trigger_end_mm","early_peak_s","onset_s","position_mm",
          "fit_mm","angle_deg","shaft_samples","start_observations","end_observations","accepted","verified_mm",
          "verified_deg","start_faults","end_faults")}
    if r["mode"]=="A":
        assert m["accepted"] and not m["start_faults"] and not m["end_faults"]
    out={k:z[k] for k in ("id","ordinal","mode","index","face","khz","passed","events","reserve","extra",
           "worst_early_late_mm","reserve_mm","early_fast_mm","late_fast_mm","early_mm","late_mm",
           "request_ms","unloaded_ms","at_guard_ms","trigger_mm","spring_at_N","shaft_change_mm","rack_change_mm",
           "ticks","upper_N","least_contact_N","least_travel_mm","last_pressed_mm","hold_peak_N",
           "last_spring_N","peak_axis_mm_s","wrist_N","wrist_Nm","spring_N","spring_mm","slip_mm",
           "head_N","min_phase_contact","park_mm","park_deg","retries","interventions")}
    out.update(diameter_mm=round(1000.*c["diameter"]),mark_mm=error,button_mm=round(1000.*c["button_offset"]),
               rate_N_m=int(c["trigger_k"]),first_event_s=min(r.get("event_s",{}).values(),default=None),
               dx_m=estimate[0],dy_m=estimate[1],yaw_rad=estimate[2],**extra)
    return out


def results(g):
    switch_auto.exact(g)
    rows={}
    for name,func in zip(INPUTS.split(),(switch_corners,switch_ref,switch_auto)):
        assert [r["initial"] for r in g[name]]==list(func.cases())
        for minus,plus in switch_auto.marks(g[name]):
            a,b=extract(minus),extract(plus)
            assert a["mark_mm"]<b["mark_mm"]
            for r,other in ((a,b),(b,a)):
                by=(r["face"],r["khz"],r["diameter_mm"],r["button_mm"],r["rate_N_m"],r["mark_mm"])
                key=r["mode"],by
                assert key not in rows
                e=r if r["mode"]=="E" else rows.get(("E",by))
                r.update(mate=other["id"],same_metrics=minus["metrics"]==plus["metrics"],
                         same_assets=minus["assets_sha256"]==plus["assets_sha256"],
                         same_release=minus["metrics"]["separation"]==plus["metrics"]["separation"],
                         same_estimate=minus["metrics"].get("estimated")==plus["metrics"].get("estimated"),
                         mark_delta_mm=b["worst_early_late_mm"]-a["worst_early_late_mm"],
                         e_id=e and e["id"],e_delta_mm=e and r["worst_early_late_mm"]-e["worst_early_late_mm"])
                rows[key]=r
    assert len(rows)==144
    for (mode,by),r in rows.items():
        if mode=="A":
            assert r["e_id"]
        coarse=rows.get((mode,(by[0],by[1]//2,*by[2:])))
        assert bool(coarse)==(r["khz"]>4)
        r.update(coarse=coarse and coarse["id"],
                 rate_delta_mm=coarse and r["worst_early_late_mm"]-coarse["worst_early_late_mm"])
    return sorted(rows.values(),key=lambda a:a["id"])


def parts(rows):
    e,a,ref=([r for r in rows if r["id"].startswith(name+"-")] for name in
             ("switchcorners","switchauto","switchref"))
    z=[r for r in e+ref if r["diameter_mm"]==36 and r["button_mm"]==-20 and r["rate_N_m"]==1200 and r["mark_mm"]<0]
    assert (len(e),len(a),len(ref),len(z))==(64,64,16,12)
    return e,a,ref,z


def plot(g):
    e,a,_,z=parts(results(g))
    fig,axs=plt.subplots(1,3,figsize=(13.,5.25),gridspec_kw=dict(width_ratios=[1.,1.,1.1]))
    fig.subplots_adjust(left=.066,right=.98,top=.78,bottom=.244,wspace=.29)
    fig.text(.032,.923,"The diameter mark matters only with registration",fontsize=16,weight="bold")
    fig.text(.032,.854,"Simulated stick return    /    assisted station    /    24 N upper hold    /    A and B show the larger of both guarded peaks, C shows opening",fontsize=9.8,color="#455d6b")
    for j,(ax,pool) in enumerate(zip(axs,(e,a))):
        for i,d in enumerate((28,36)):
            for h,face in enumerate(("Full","Step")):
                for k,err in enumerate(MARKS):
                    q=[r for r in pool if r["diameter_mm"]==d and r["mark_mm"]==err and r["face"]==face]
                    assert len(q)==8
                    x=2*i+k+(h-.5)*.28+np.linspace(-.082,.082,8)
                    ax.scatter(x,[r["worst_early_late_mm"] for r in q],s=22,alpha=.79,color=COLORS[h],marker="oD"[h],
                               label=face if i==k==0 else None)
        ax.set(xlim=(-.45,3.45),xticks=range(4),xticklabels=["28\n−0.4","28\n+0.4","36\n−0.4","36\n+0.4"])
        ax.set_title(("A    Known pose + delay","B    Synthetic registration")[j],loc="left",fontsize=11)
        ax.set_xlabel("Diameter and mark error (mm)")
    axs[0].set_ylabel("Guarded travel (mm)")
    ax=axs[2]
    for j,mode in enumerate(("M","E")):
        for h,face in enumerate(("Full","Step")):
            q=sorted((r for r in z if r["mode"]==mode and r["face"]==face),key=lambda r:r["khz"])
            assert [r["khz"] for r in q]==[4,8,16]
            ax.plot(range(3),[r["trigger_mm"] for r in q],color=COLORS[h],
                    marker="oD"[h],ms=4.,ls=("--","-")[j],lw=1.35)
    ax.set(xticks=range(3),xticklabels=["4","8","16"],xlim=(-.28,2.28),xlabel="Integration (kHz)")
    ax.set_title("C    36 mm, −20 mm, 1,200 N/m",loc="left",fontsize=10.7)
    for j,ax in enumerate(axs):
        ax.axhline(1.60,lw=1.15,color="#aa3a32")
        ax.axhline(1.50,lw=1.,color="#607888",ls=":")
        ax.set_ylim((0.97 if j<2 else .64),1.633)
    fig.legend(*axs[0].get_legend_handles_labels(),loc="lower left",bbox_to_anchor=(.052,.012),frameon=False,ncol=2,fontsize=9.6)
    fig.text(.305,.044,"Solid red  1.60 mm     /     dotted  1.50 mm     /     C only    dashed  reference M    ·    solid  delayed E",fontsize=9.4,color="#455d6b")
    save(fig,"switches")


def report(g):
    rows=results(g)
    e,a,ref,z=parts(rows)
    assert all(r["reserve"] for r in rows)
    assert all(r["unloaded_ms"]==(152.5 if r["mode"]=="M" else 182.5) for r in z)
    assert all(r["start_observations"]==r["end_observations"]==1 for r in a)
    assert sum(r["extra"] for r in e)==62
    assert all(r["same_metrics"] and r["same_assets"] for r in e+ref)
    assert all(r["same_assets"] for r in a)
    worst=max(a,key=lambda r:r["worst_early_late_mm"])
    signed=[r for r in a if r["mark_mm"]>0]
    identical=lambda k:sum(r[k] for r in signed)
    lines=["# F38u, w and x · release on different stick handles","",
         "![Diameter, marking and integration](figures/switches.svg)","",
         "All 144 completed simulated returns meet the operating",
         "gates, 1.60 mm travel and 36 mm/s drive checks. The",
         "stricter 1.50 mm comparison changes under registration",
         "and time refinement. Keep the 24 N supported hold for",
         "further trials. Measure the real button before inferring",
         "tool compatibility.","",
         "## Which settings exercised the mark?","",
         "These tests use one prepared station, rail and parking",
         "heel with the same stick motion and M1 motor. Faces are",
         "full and the prior 14 × 44 mm stepped end. All use the",
         "[24 N schedule](parkload.md). Cross 28 or 36 mm diameter,",
         "±0.4 mm marking error, ±20 mm button position and 1,200",
         "or 1,700 N/m switch stiffness at 4 and 8 kHz.","",
         "M is a known-state reference and E adds execution error.",
         "Both bypass the synthetic detector. In E all 32 pairs",
         "differing only in the mark reproduce identical assets,",
         "measurements and decisions. The 16 added clock and M",
         "checks also form eight exact pairs. Count these as 40",
         "distinct settings and their repeats.","",
         "A estimates station pose from a synthetic depth view.",
         "Only mode and identity fields change between E and A.",
         f'Among 32 A mark pairs, {identical("same_estimate")} have identical logged estimates,',
         f'{identical("same_release")} have identical release histories and {identical("same_metrics")} match all metrics.',
         "These compare recorded precision. All 64 acquire and",
         "verify with one view at each end and no retries or",
         "interventions. Start position error ranges from",
         f'{low(a,"position_mm"):.3f} to {high(a,"position_mm"):.3f} mm. Peak heading error is {high(a,"angle_deg"):.3f}°.',
         f'The largest absolute change in guarded travel is {max(abs(r["mark_delta_mm"]) for r in a):.4f} mm',
         f'between mark signs and {max(abs(r["e_delta_mm"]) for r in a):.4f} mm between A and E.',
         "The second contrast changes the state estimator as a whole.","",
         "| Mode | Diameter / error (mm) | Reserve /16 | Extra /16 | Peak guarded (mm) | Min held (mm) | Min contact (N) | Peak axis (mm/s) |",
         "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for pool in (e,a):
        for d in (28,36):
            for err in MARKS:
                q=[r for r in pool if r["diameter_mm"]==d and r["mark_mm"]==err]
                assert len(q)==16
                lines.append(f'| {q[0]["mode"]} | {d} / {err:+.1f} | {sum(r["reserve"] for r in q)} | '
                      f'{sum(r["extra"] for r in q)} | {high(q,"worst_early_late_mm"):.6f} | '
                      f'{low(q,"least_travel_mm"):.3f} | {low(q,"least_contact_N"):.3f} | {high(q,"peak_axis_mm_s"):.3f} |')
    lines+=["","Guarded travel takes the larger of the two switch peaks",
         "outside the intended activation interval. Extra requires",
         "≤1.50 mm. The hold check covers every integration tick",
         "in the last 250 ms before release, with the lower request",
         "at 36 N. All runs activate the switch and finish at zero.",
         f'Across all 144 the peak spring is {high(rows,"spring_N"):.3f} N, maximum',
         f'wrist moment {high(rows,"wrist_Nm"):.3f} N·m and peak slip {high(rows,"slip_mm"):.3f} mm.',
         f'Worst registered return `{worst["id"]}` leaves',
         f'{worst["reserve_mm"]:.4f} mm to the development threshold with the {worst["face"].lower()} pad,',
         f'{worst["diameter_mm"]} mm handle, {worst["mark_mm"]:+.1f} mm marking error, {worst["button_mm"]:+d} mm offset',
         f'and {worst["rate_N_m"]:,} N/m switch at {worst["khz"]} kHz.',"",
         "## A small margin depends on integration rate","",
         "Keep both signs on the 36 mm, −20 mm, 1,200 N/m start.",
         "Below each cell gives the measured opening travel after",
         "170 ms plus one integration tick. Each mark repeat agrees",
         "exactly. The 16 kHz cases preserve the control clocks.","",
         "| Mode | Face | 4 kHz (mm) | 8 kHz | 16 kHz | Change 4→8 / 8→16 (mm) |",
         "|---|---|---:|---:|---:|---:|"]
    for mode in ("M","E"):
        for face in ("Full","Step"):
            q=sorted((r for r in z if r["mode"]==mode and r["face"]==face),key=lambda r:r["khz"])
            x,y,w=[r["trigger_mm"] for r in q]
            lines.append(f'| {mode} | {face} | {x:.6f} | {y:.6f} | {w:.6f} | {y-x:+.6f} / {w-y:+.6f} |')
    lines+=["","The stepped E route exceeds the extra comparison at",
         "4 kHz and recovers it at both finer settings. Under M",
         "the opening command arrives at 0 ms and the sampled",
         "spring force first reverses at 152.5 ms. Under E the",
         "request arrives at 25 ms with reversal at 182.5 ms.",
         "Other execution differences coexist. This comparison",
         "cannot isolate a pure 25 ms effect or exclude intervening",
         "oscillations. Recheck the worst A start on the wider",
         "finger before treating either margin as repeatable.","",
         "[144 motions](switches.csv) · [Station code](../robot/stand.py) ·",
         "[Protocol](../paper/experiments.md). Rebuild with `python -m scripts.switch_report`.","",
         *sources(g),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        write_table(E/"switches.csv",results(g))
        style()
        plot(g)
        (E/"switches.md").write_text(report(g))
