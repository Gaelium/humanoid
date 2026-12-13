"""F38r. Paired release timing and a per-step audit of the supported hold."""
import numpy as np

from robot.storage import Budget
from scripts import park_request,release_grid as rg,switch_views
from scripts.cloth_report import E,style,groups,save,plt,COLORS,write_table,sources
from scripts.drive_sample import high,low

INPUTS="pressedge pressbroad parkload parkall switchfilm"


def audit(r):
    c,m=r["initial"],r["metrics"]["hold"]
    a=np.array(m["series"]+[m["last"]])
    assert a.shape==(21,8) and np.isfinite(a).all()
    assert m["ticks"]==round(.25/c["dt"])
    np.testing.assert_allclose(a[:,0],np.r_[np.arange(-250.,0.,12.5),-1000*c["dt"]],rtol=0,atol=1.e-7)
    assert np.all(a[:,2]==36.) and m["lower_min_N"]==m["lower_max_N"]==36.
    target=c["park_request"]
    assert a[0,1]==36 and a[-1,1]==m["upper_min_N"]==target
    assert np.all(np.diff(a[:,1])<=0.) and (m["first_change_ms"] is None)==(target==36.)
    assert np.all(a[:,4:6].min(axis=0)>=m["least_N"]) and a[:,6].min()>=m["minimum_mm"]
    assert a[:,3].min()>=m["min_spring_N"] and a[:,3].max()<=m["max_spring_N"]
    assert (m["minimum_mm"]<2.)==("hold_button" in r["events"])
    assert (min(m["least_N"])<=.05)==("hold_contact" in r["events"])
    return dict(upper_N=target,ticks=m["ticks"],first_change_ms=m["first_change_ms"],
                least_travel_mm=m["minimum_mm"],least_contact_N=min(m["least_N"]),
                hold_peak_N=m["max_spring_N"],last_spring_N=a[-1,3],last_deflection_mm=a[-1,7],
                last_pressed_mm=a[-1,6],last_left_N=a[-1,4],last_right_N=a[-1,5])


def results(g):
    park_request.controls(g)
    selection=park_request.choose(g["parkload"])
    assert selection==24
    assert [r["initial"] for r in g["parkall"]]==list(park_request.repeat(selection))
    d={}
    traces=[]
    for i,r in enumerate(g["parkload"]):
        h=audit(r)
        row=rg.observe(r)|h|rg.trigger_report.test_trace(r,rg.LAWS)
        row.update(prior=g["pressedge"][i%8]["id"],control=g["parkload"][i%8]["id"])
        assert row["request_ms"]==25. and row["unloaded_ms"] is not None
        traces.append(row)
        if h["upper_N"]==selection:
            d[rg.identity(r)]=r
    assert len(d)==8
    before={rg.identity(r):r for r in g["pressbroad"]}
    coarse={rg.identity(r):r for r in g["parkall"]}
    assert before.keys()==coarse.keys() and len(coarse)==192
    rows=[]
    for (i,k),r in coarse.items():
        old=before[i,k]
        assert r["initial"]==dict(old["initial"],park_request=selection)
        assert r["assets_sha256"]==old["assets_sha256"]
        for key in ("slip_mm","path_mm","end_mm","peak_drag_N"):
            assert old["metrics"][key]==r["metrics"][key]
        prev=d.get((i,k))
        if prev:
            rg.equality(prev,r)
        base=coarse[i,4]
        assert r["initial"]==dict(base["initial"],dt=.001/k)
        row=rg.observe(r)|audit(r)
        peak=row["worst_early_late_mm"]
        orig=park_request.max_button(old)
        row.update(control=old["id"],prior_reserve=rg.observe(old)["reserve"],prior_mm=orig,
            change_mm=peak-orig,diagnostic=prev and prev["id"],coarse=base["id"],
            clock_delta_mm=peak-park_request.max_button(base),
            shift_mm=row["park_mm"]-old["metrics"]["park_mm"],
            shift_deg=row["park_deg"]-old["metrics"]["park_deg"])
        rows.append(row)
    assert sum(bool(r["diagnostic"]) for r in rows)==8
    return traces,rows


def plot(g):
    tr,rows=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(12.3,5.1),gridspec_kw=dict(width_ratios=[1.12,1.]))
    fig.subplots_adjust(left=.079,right=.975,bottom=.211,top=.735,wspace=.23)
    fig.text(.034,.918,"A lighter grip at the stand leaves less travel at release",fontsize=16.,weight="bold")
    fig.text(.034,.842,"Assisted stick vacuum   /   24 mm/s opening request   /   the lower hand still requests 36 N until release",color="#435d6e",fontsize=10.)
    for i in range(196,200):
        for j,k in enumerate((4,8)):
            z=[r for r in tr if r["index"]==i and r["khz"]==k]
            a.plot([r["upper_N"] for r in z],[r["trigger_mm"] for r in z],color=COLORS[j],marker="oD"[j],
                label=f"{k} kHz" if i==196 else None,lw=1.,alpha=.90,ms=4.2)
    a.set(xticks=[18,24,36],xlim=(37,17),ylim=(1.035,1.68),ylabel="Button travel at guard (mm)",xlabel="Parked upper request (N)")
    a.legend(frameon=False,fontsize=9.5,loc="lower left")
    a.set_title("A    Same four E starts and 25 ms command delay",loc="left",fontsize=10.7)
    b.plot([.8,1.7],[.8,1.7],lw=1.,color="#455d6b")
    for j,k in enumerate((4,8)):
        z=[r for r in rows if r["khz"]==k]
        b.scatter([r["prior_mm"] for r in z],[r["worst_early_late_mm"] for r in z],s=23,alpha=.69,c=COLORS[j],marker="oD"[j])
    inc=next(r for r in rows if r["change_mm"]>0)
    b.annotate("+0.019 mm",xy=(inc["prior_mm"],inc["worst_early_late_mm"]),xytext=(.93,1.434),
               arrowprops=dict(arrowstyle="->",color="#455d6b"),fontsize=9.)
    b.set(xlim=(.8,1.67),ylim=(.8,1.67),xlabel="Prior worst travel (36 N), mm",ylabel="Revised worst travel (24 N), mm")
    b.set_title("B    All 192 matched runs",loc="left",fontsize=10.7)
    for ax in (a,b):
        ax.axhline(1.60,ls="--",lw=1.,color="#af3c37")
    a.axhline(1.50,ls=":",lw=1.,color="#af3c37")
    fig.text(.078,.033,"Dashed line at 1.60 mm. Dotted selection gate at 1.50 mm. B takes the largest early or late travel on either observation clock. Points overlap.",fontsize=9.,color="#455d6b")
    save(fig,"parkload")


def report(g):
    tr,rows=results(g)
    takes=switch_views.inspect(g)
    assert all(r["passed"] for r in tr+rows)
    assert all(r["extra"] and r["loss_ms"]==r["trigger_end_mm"]==r["interventions"]==r["retries"]==0 for r in rows)
    assert sum(r["prior_reserve"] for r in rows)==191
    def span(z,key):
        return f"{low(z,key):.3f}–{high(z,key):.3f}"
    up=[r for r in rows if r["change_mm"]>0]
    assert len(up)==1
    top=max(rows,key=lambda r:r["worst_early_late_mm"])
    lines=["# F38r and t · ease the parked grip before opening","",
        "![Paired release](figures/parkload.svg)","",
        "Keep a 24 N upper request on the supported stick for the next",
        "test. All 192 simulated returns met the original gates, the",
        "continuous hold test and both development limits. The largest",
        f'travel was {top["worst_early_late_mm"]:.6f} mm on {top["mode"]} {top["index"]} at {top["khz"]} kHz',
        f'(`{top["id"]}`). Peak shaft or slider speed was {high(rows,"peak_axis_mm_s"):.3f} mm/s,',
        f'peak spring load {high(rows,"spring_N"):.3f} N. These are repeated',
        "development starts with a rail, heel and simulated switch.","",
        "## A change in stored load","",
        "On the final pause the upper request falls smoothly from 36 N",
        "between 250 and 100 ms before release. The regulator ceiling is",
        "still 31.5 N. Lower demand stays at 36 N. The drive continues to",
        "close until the same delayed opening packet at +25 ms on E.",
        "The control reproduces eight [F38q](release_grid.md) traces exactly",
        "after removing the new hold observer. The next 16 trials vary",
        "only upper demand. Reversal uses 2.5 ms samples of spring force.",
        "The +170 ms guard precedes the first reversed force in all 24.","",
        "| Upper request (N) | Final spring (N) | Reversal (ms) | Travel at guard (mm) | Peak (mm/s) | ≤1.50 mm and ≤36 mm/s |",
        "|---:|---:|---:|---:|---:|---:|"]
    for load in park_request.LEVELS:
        z=[r for r in tr if r["upper_N"]==load]
        lines.append(f'| {load} | {span(z,"last_spring_N")} | {span(z,"unloaded_ms")} | {span(z,"trigger_mm")} | {high(z,"peak_axis_mm_s"):.3f} | {sum(r["extra"] for r in z)}/8 |')
    inc=up[0]
    lines+=["","Both reductions qualified. The smaller change in command",
        "was repeated on eight seeds, M reference, E execution and A",
        "synthetic registration, two pads, two motors and two time steps.",
        "All eight overlapping records matched the diagnostic metrics",
        "exactly after removing the release trace. Each hold includes",
        "1,000 or 2,000 integration steps. The smallest button travel",
        f'was {low(rows,"least_travel_mm"):.3f} mm against a 2 mm activation proxy,',
        f'and the least reaction on either upper pad was {low(rows,"least_contact_N"):.3f} N.',
        "All ended at zero travel. No retries or interventions.","",
        "| Mode | Runs | Max early (mm) | Max late (mm) | Grip slip (mm) | Wrist (N m) | Min tip margin (mm) | Max park error (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|"]
    for mode in ("M","E","A"):
        z=[r for r in rows if r["mode"]==mode]
        lines.append(f"| {mode} | {len(z)} | "+" | ".join(f"{v:.3f}" for v in
            (high(z,"early_fast_mm"),high(z,"late_fast_mm"),high(z,"slip_mm"),high(z,"wrist_Nm"),low(z,"tip_mm"),high(z,"park_mm")))+" |")
    lines+=["",f'The maximum early or late reading fell in {sum(r["change_mm"]<0 for r in rows)} runs and',
        f'was unchanged in {sum(r["change_mm"]==0 for r in rows)}. `{inc["id"]}` rose',
        f'from {inc["prior_mm"]:.6f} to {inc["worst_early_late_mm"]:.6f} mm. Changing time step',
        f'moved the worst reading by up to {max(abs(r["clock_delta_mm"]) for r in rows):.6f} mm.',
        "The decision agrees at both rates. Grip slip, path, end error and",
        "peak drag were unchanged. Final parking error changed by at most",
        f'{max(abs(r["shift_mm"]) for r in rows):.6f} mm and {max(abs(r["shift_deg"]) for r in rows):.6f} degrees.',
        "Probe handle diameter, marking error, button position and stiffness",
        "next. The household switch curve and physical jaw remain unmeasured.","",
        "## Recorded repeats","",
        "Two full returns and two 10× slow close views retain the original",
        "8 kHz dynamics, source IDs and outcomes. On E 196 the first",
        "guard frame at +170.000 ms uses travel at +170.125 ms.",
        f'The values are {takes[0]["residual_mm"]:.6f} and {takes[1]["residual_mm"]:.6f} mm.',
        "The moving image illustrates contact. The switch coordinate",
        "supplies the measurement. Repeats add no independent trials.","",
        "[Trace pairs](parkload.csv) · [Regression](parkall.csv) ·",
        "[Camera index](switchfilm.json) · [Edit and replay](../video/switch.md).",
        "Rebuild with `python -m scripts.park_report`.","",
        *sources({k:g[k] for k in ("parkload","parkall","switchfilm")}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(16_000_000):
        g=groups(INPUTS)
        tr,rows=results(g)
        write_table(E/"parkload.csv",tr)
        write_table(E/"parkall.csv",rows)
        style()
        plot(g)
        (E/"parkload.md").write_text(report(g))
