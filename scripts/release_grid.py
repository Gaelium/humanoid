"""F38n and q. Compare the delayed switch after a wider grip regression."""
import numpy as np

from robot.storage import Budget
from scripts import press_broad,press_edge,trigger_report,middle_report
from scripts.cloth_report import E,style,groups,save,plt,COLORS,write_table,sources
from scripts.drive_sample import reading,traffic,high,low

INPUTS=trigger_report.INPUTS+" pressbroad pressedge"
LAWS=[("early",u/1000.) for u in press_edge.LIMITS]


def equality(traced,plain):
    assert traced["initial"]==dict(plain["initial"],release_trace=True)
    for key in ("assets_sha256","events","event_s","retries","outcome"):
        assert traced[key]==plain[key]
    assert {k:v for k,v in traced["metrics"].items() if k!="separation"}==plain["metrics"]


def identity(r):
    c=r["initial"]
    return c["matched_case"],round(.001/c["dt"])


def observe(r):
    i,k=identity(r)
    m=r["metrics"]
    peak=press_broad.max_button(r)
    speed=press_broad.max_speed(r)
    ok=r["outcome"]=="pass"
    stats={key:m[key] for key in ("early_mm","late_mm","park_mm","park_deg","trigger_end_mm","loss_ms",
                                   "path_mm","end_mm","heading_error_deg","speed_ratio","speed_peak")}
    return dict(**reading(r),**traffic(r),**stats,index=i,khz=k,
                worst_early_late_mm=peak,ordinary_room_mm=1.80-peak,
                reserve_mm=1.60-peak,peak_axis_mm_s=speed,speed_room_mm_s=36.-speed,
                reserve=ok and peak<=1.60 and speed<=36.,
                extra=ok and peak<=1.50 and speed<=36.,
                min_phase_contact=min(m["ground_by_phase"].values()))


def results(g):
    (base,mid),(fine,small)=middle_report.sets(g)
    selected=press_broad.choose(g)
    assert selected==press_edge.KEY and press_edge.choose(g["pressedge"]) is None
    settings=list(press_broad.cases(selected))
    expected=[dict(c,dt=dt) for dt in (.00025,.000125) for c in settings]
    assert len(expected)==192 and expected==[r["initial"] for r in g["pressbroad"]]
    earlier={identity(r):r for r in g["pressmargin"] if press_broad.key(r)==selected}
    broad={identity(r):r for r in g["pressbroad"]}
    assert len(earlier)==12 and len(broad)==192 and earlier.keys()<=broad.keys()
    rows=[]
    for (i,k),r in broad.items():
        c=r["initial"]
        prev=(base if k==4 else fine).get(i)
        middle=(mid if k==4 else small).get(i)
        if prev:
            assert c==dict(prev["initial"],series=dict(prev["initial"]["series"],spring="early",opening=.024))
            assert c==dict(middle["initial"],series=dict(middle["initial"]["series"],spring="early",opening=.024))
        control=earlier.get((i,k))
        if control:
            equality(control,r)
        coarse=broad[i,4]
        assert c==dict(coarse["initial"],dt=.001/k)
        row=observe(r)
        row.update(prior_trace=control and control["id"],
            staged=prev and prev["id"],staged_flags=prev and " ".join(prev["events"]),
            middle=middle and middle["id"],middle_flags=middle and " ".join(middle["events"]),
            coarse=coarse["id"],delta_mm=row["worst_early_late_mm"]-press_broad.max_button(coarse))
        rows.append(row)
    assert sum(bool(r["middle"]) for r in rows)==128
    edges=[]
    for r in g["pressedge"]:
        control=broad[identity(r)]
        if press_broad.key(r)==selected:
            equality(r,control)
        else:
            c=control["initial"]
            assert r["initial"]==dict(c,release_trace=True,series=dict(c["series"],opening=press_broad.key(r)[1]))
        e=observe(r)
        e.update(trigger_report.test_trace(r,LAWS))
        e.update(control=control["id"],switch_change_mm=e["trigger_mm"]-control["metrics"]["late_fast_mm"])
        edges.append(e)
    assert len(edges)==24 and all(r["request_ms"]==25. for r in edges)
    return rows,edges


def plot(g):
    rows,edges=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(12.3,5.),gridspec_kw=dict(width_ratios=[1.48,1.]))
    fig.subplots_adjust(left=.076,right=.983,bottom=.208,top=.75,wspace=.18)
    fig.text(.033,.926,"The broader test finds a late release on a different jaw",fontsize=16.,weight="bold")
    fig.text(.033,.854,"Assisted vacuum simulation   /   largest button travel outside the allowed window   /   one 25 ms lag on all traced E starts",color="#455d6b",fontsize=9.8)
    seeds=sorted({r["seed"] for r in rows})
    for j,k in enumerate((4,8)):
        y=[high([r for r in rows if r["seed"]==s and r["khz"]==k],"worst_early_late_mm") for s in seeds]
        a.scatter(np.arange(len(y))+(j-.5)*.22,y,s=36,c=COLORS[j],marker="oD"[j],label=f"{k} kHz",zorder=3)
    a.set(xticks=range(len(seeds)),xticklabels=seeds,ylabel="Button travel (mm)",xlabel="Start seed",ylim=(.70,1.75),xlim=(-.5,len(seeds)-.5))
    a.tick_params(axis="x",labelsize=9)
    a.legend(loc="lower right",frameon=False,ncol=2,fontsize=9.)
    for i in range(196,200):
        for h,u in enumerate(press_edge.LIMITS):
            pair=[r for r in edges if r["opening_mm_s"]==u and r["index"]==i]
            assert [r["khz"] for r in pair]==[4,8]
            x=h+.105*(i-197.5)+np.array([-.024,.024])
            y=[r["trigger_mm"] for r in pair]
            b.plot(x,y,lw=.93,c="#435d6e")
            for j in range(2):
                b.scatter(x[j],y[j],s=23,c=COLORS[j],marker="oD"[j],zorder=3)
    b.set(xticks=range(3),xticklabels=press_edge.LIMITS,xlabel="Opening command (mm/s)",ylim=(1.27,1.65),xlim=(-.42,2.42))
    for ax,v,label in ((a,1.6,"A    24 runs per seed at 24 mm/s"),(b,1.5,"B    Four E starts per speed on seed 41095")):
        ax.set_title(label,fontsize=10.8,loc="left")
        ax.axhline(v,ls="--",color="#a0393d",lw=1.)
    fig.text(.077,.03,"Dashed limits are 1.60 mm in A and 1.50 mm in B. Lines connect 4 and 8 kHz on E 196–199, ordered left to right within each group.",fontsize=9.,color="#455d6b")
    save(fig,"release_grid")


def report(g):
    rows,edges=results(g)
    worst=max(rows,key=lambda r:r["worst_early_late_mm"])
    assert (worst["index"],worst["khz"],worst["mode"],worst["face"],worst["motor"])==(196,8,"E","Full","M1")
    assert sum(r["reserve"] for r in rows)==191 and all(r["passed"] for r in rows+edges)
    assert all(r["trigger_end_mm"]==0. and r["loss_ms"]==0 for r in rows)
    lines=["# F38n and q · parked switch sensitivity","",
          "![Two simulation rates](figures/release_grid.svg)","",
          "The same Early spring with a 24 mm/s opening request clears",
          "all 192 operating checks. It misses the development reserve once.",
          f'The full M1 pad on E 196, `{worst["id"]}`, leaves',
          f'{worst["late_fast_mm"]:.6f} mm at 8 kHz. This leaves {worst["ordinary_room_mm"]:.3f} mm',
          "to the 1.80 mm fast gate. All final button readings are zero.",
          "A terminal score alone would discard the difference.","",
          "Eight starts cross three modes, two pad shapes and two motor",
          "models on the assisted stick return. M uses reference commands.",
          "E includes execution noise. A adds synthetic registration and",
          "verification. All use a rail, heel and simulated trigger. The",
          "two integration rates share every scheduled command. Twelve",
          "prior traces in [F38m](trigger.md) and eight new ones in F38q",
          "match exactly after dropping only the separation observer.","",
          "| Mode | kHz | Reserve | Fast before / after (mm) | Sampled before / after (mm) | Wrist (N m) | Tip min (mm) | Wheel slip (mm) | Park mm / degrees |",
          "|---|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for mode in ("M","E","A"):
        for k in (4,8):
            z=[r for r in rows if r["mode"]==mode and r["khz"]==k]
            assert len(z)==32
            pairs=[" / ".join(f"{high(z,key):.4f}" for key in keys) for keys in
               (("early_fast_mm","late_fast_mm"),("early_mm","late_mm"),("park_mm","park_deg"))]
            lines.append(f'| {mode} | {k} | {sum(r["reserve"] for r in z)}/32 | {pairs[0]} | {pairs[1]} | '+
                         f'{high(z,"wrist_Nm"):.3f} | {low(z,"tip_mm"):.1f} | {high(z,"wheel_slip_mm"):.3f} | {pairs[2]} |')
    lines+=["","All travel entries show maxima. Grip drift reaches",
        f'{high(rows,"slip_mm"):.3f} mm, with no logged grip loss. The smallest',
        f'floor contact fraction is {low(rows,"floor_fraction"):.4f} overall and {low(rows,"min_phase_contact"):.4f}',
        f'in a single phase. Peak duty ratios are {high(rows,"duty_ratio"):.3f} overall',
        f'and {high(rows,"active_duty"):.3f} during the stroke. Arm speed reaches',
        f'{100*high(rows,"speed_ratio"):.2f}% of the assumed limit. Shaft and slide speeds reach',
        f'{high(rows,"shaft_mm_s"):.3f} and {high(rows,"slider_mm_s"):.3f} mm/s. Peak spring load is',
        f'{high(rows,"spring_N"):.3f} N. [All 192](release_grid.csv) include prior IDs and',
        "flags for 128 matched Staged and Middle controls. The remaining",
        "64 fine E and A cases have no such prior pair.","",
        "## More speed at fixed delay","",
        "On seed 41095 every E opening request first arrives at 25 ms.",
        "F38q keeps the original guard and asks for an extra 0.10 mm of",
        "room before spending another full regression on faster motion.","",
        "| mm/s | At most 1.50 mm and 36 mm/s | Peak travel (mm) | Worst case | Peak speed (mm/s) |",
        "|---|---:|---:|---|---:|"]
    for u in press_edge.LIMITS:
        z=[r for r in edges if r["opening_mm_s"]==u]
        w=max(z,key=lambda r:r["trigger_mm"])
        lines.append(f'| {u} | {sum(r["extra"] for r in z)}/8 | {w["trigger_mm"]:.6f} | E {w["index"]} at {w["khz"]} kHz | {high(z,"peak_axis_mm_s"):.3f} |')
    lines+=["","### E 196 · same return, two integration clocks","",
        "| mm/s | kHz | Shaft change (mm) | Mean rack change (mm) | Guide (mm) | Spring (N) | Button (mm) | Unloaded (ms) |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for r in [r for r in edges if r["index"]==196]:
        lines.append(f'| {r["opening_mm_s"]:.0f} | {r["khz"]} | '+
          " | ".join(f'{r[key]:.6f}' for key in ("shaft_change_mm","rack_change_mm","center_mm","spring_at_N","trigger_mm"))+
          f' | {r["unloaded_ms"]:.1f} |')
    lines+=["","States are recorded at 170 ms plus one tick. Loads are evaluated",
        "at the beginning of the step. Unloading is the first nonnegative",
        "spring sample on the 2.5 ms trace. At 24 mm/s the change in",
        "rack displacement differs by under 0.001 mm between grids.",
        "Button position differs by 0.094 mm. At 25 mm/s E 196 actually",
        "leaves more travel at 4 kHz. A shared command clock does not",
        "give converged switch contact. A smaller timestep and physical",
        "switch curve would be needed to resolve the residual.","",
        "Keep the 24 mm/s command and test easing the upper grip only",
        "after returning to the stand. Neither faster speed qualified.",
        "This remains a development test. Household vacuum fit and the",
        "[physical spring](cell.md) are unverified.","",
        "[All 24 traces](release_edge.csv) include the matched IDs.",
        "Regenerate with `python -m scripts.release_grid`.","",
        *sources({k:g[k] for k in ("pressbroad","pressedge")}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        large,small=results(g)
        write_table(E/"release_grid.csv",large)
        write_table(E/"release_edge.csv",small)
        style()
        plot(g)
        (E/"release_grid.md").write_text(report(g))
