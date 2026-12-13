"""F36u. Translate fixed contact through a material grid without moving a sheet."""
import numpy as np

from robot.storage import Budget
from robot.flat_pressure import RULES,PHASE,per_cell,depth
from scripts.flat_trials import cases,ranking
from scripts.cloth_report import groups,style,save,plt,COLORS,E,write_table,sources

INPUTS="flatrule"
NAMES={"nodes":"Shared nodes","centers":"Centroids","orbit":"Three-point orbit"}


def results(g):
    data=g[INPUTS]
    assert [r["initial"] for r in data]==list(cases())
    detail,totals=[],[]
    for k,(rule,order) in enumerate(RULES):
        d=data[k*96:(k+1)*96]
        metrics=[r["metrics"] for r in d]
        count=per_cell(rule,order)
        passes=0
        for r in d:
            c,m=r["initial"],r["metrics"]
            assert (c["rule"],c["order"])==(rule,order) and m["sites_per_cell"]==count
            cells=160//c["pitch_mm"]
            assert m["cells"]==cells**2 and m["area_m2"]==.0256
            n=(cells*order+1)**2 if rule=="nodes" else count*cells**2
            assert m["points"]==n and m["passed"]+m["failed"]==m["phases"]==len(PHASE)
            assert (m["failed"]==0)==(not r["events"])
            assert m["missed"]<=m["failed"] and (m["missed"]==0)==(m["active_min"]>0)
            assert abs(m["indent_mm"]-1000.*depth(c["load_N"],.001*c["span_mm"]))<1.e-6
            assert max(abs(np.asarray(m["line_N"])[:,2]/c["load_N"]-1.))<=m["vertical"]+1.1e-6
            passes+=not r["events"]
            u,v=PHASE[m["worst_phase"]]
            info={key:c[key] for key in ("rule","order","pitch_mm","diagonal","span_mm","angle","load_N")}
            summary={k:v for k,v in m.items() if k not in ("line_N","extreme_force_N")}
            detail.append(dict(id=r["id"],**info,**summary,u_pitch=u,v_pitch=v,
                fx_N=m["extreme_force_N"][0],fy_N=m["extreme_force_N"][1],
                fz_N=m["extreme_force_N"][2],flags=" ".join(r["events"])))
        worst=max(d,key=lambda r:r["metrics"]["peak"])
        totals.append(dict(rule=rule,order=order,sites_per_cell=count,envelopes=passes,
            phases=sum(m["passed"] for m in metrics),failed=sum(m["failed"] for m in metrics),
            lost=sum(m["missed"] for m in metrics),peak=max(m["peak"] for m in metrics),
            vertical=max(m["vertical"] for m in metrics),lateral=max(m["lateral"] for m in metrics),
            center_mm=max(m["center_mm"] for m in metrics),rms=np.sqrt(np.mean([m["rms"]**2 for m in metrics])),
            worst=worst["id"],worst_key=worst["metrics"]["worst_key"],
            ten_mm_pass=sum(m["failed"]==0 for m in metrics if m["cells"]==256),
            five_mm_pass=sum(m["failed"]==0 for m in metrics if m["cells"]==1024)))
    for limit,preferred in ((24,4),(216,12)):
        index=min((j for j,r in enumerate(totals) if r["sites_per_cell"]<=limit),
                  key=lambda j:ranking([r["metrics"] for r in data[96*j:96*(j+1)]]))
        assert RULES[index]==("nodes",preferred)
    return detail,totals


def plot(g):
    rows,reduce=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(12.0,5.36))
    fig.subplots_adjust(left=.079,right=.975,bottom=.177,top=.752,wspace=.26)
    fig.text(.04,.919,"A stationary fingertip can lose all simulated support",weight="bold",fontsize=17.)
    fig.text(.04,.842,"Static pressure calculation    /    undeformed sheet    /    208,896 offsets    /    fixed force law at every resolution",fontsize=10.7)
    for j,(rule,label) in enumerate(NAMES.items()):
        d=[r for r in reduce if r["rule"]==rule]
        a.plot([r["sites_per_cell"] for r in d],[r["peak"] for r in d],color=COLORS[j],
               marker="o^s"[j],ms=5,lw=1.55,label=label)
    a.axhline(1.,ls="--",color="#778a92",lw=1.)
    a.set(xscale="log",yscale="log",xlabel="Interior sites per mesh cell",ylabel="Worst error / allowed error")
    a.set_xticks([1,4,16,36,72,144,216],["1","4","16","36","72","144","216"])
    a.set_yticks([.5,1.,2.,5.,10.,20.,50.,100.],["0.5","1","2","5","10","20","50","100"])
    a.set_title("A    Sensitivity per sample budget",loc="left")
    a.legend(frameon=False,fontsize=8.7,loc="lower left")
    b.axhspan(.95*1.07,1.05*1.07,color="#c8e5e2")
    b.axhline(1.07,lw=1.,ls="--",color="#556b75")
    for i,j in enumerate((108,300,588)):
        c=g[INPUTS][j]
        q=c["initial"]["order"]
        assert q==(2,4,12)[i] and c["initial"]["load_N"]==1.07
        z=np.array(c["metrics"]["line_N"])[:,2]
        b.plot(PHASE[64:80,0]*10,z,marker="^so"[i],color=COLORS[(1,2,0)[i]],lw=1.5,ms=4.7,label=f"Order {q}")
    b.set_title("B    Fixed indentation for 1.07 N",loc="left")
    b.set(xlabel="Offset across the sheet (mm)",ylabel="Vertical reaction (N)",ylim=(-.12,3.42))
    b.legend(ncols=3,frameon=False,fontsize=8.75,loc="upper center")
    fig.text(.04,.034,"A    A value above one fails a limit.      B    104 mm nose, 10 mm mesh, 0° yaw. Green band marks ±5% of target. Lines connect sampled offsets.",fontsize=9.)
    save(fig,"flatrule")


def report(g):
    rows,summary=results(g)
    p=summary[1]
    all_pass=sum(r["envelopes"] for r in summary)
    lines=[
        "# Force variation from pressure sampling alone","",
        "![Static pressure sensitivity](figures/flatrule.svg)","",
        f'Order two loses all contact on {p["lost"]} of 12,288 tested offsets.',
        "A single 1.07 N test varies from zero to 2.875 N with no",
        "change in indentation. Order four retains contact at every",
        "offset but over the full matrix its largest vertical error is",
        "40.9%. Order twelve reduces that to 2.95%. It is the cheapest",
        "complete pass by site count. Timing still needs measurement.","",
        "## Geometry and force reference","",
        "A horizontal cylinder has an 8 mm radius and a flat end at each",
        "side. The contact layer has a 1.5 mm offset. For the same",
        "linear pressure law as the GPU grips we integrate the vertical",
        "component across the cylindrical face and around both circular",
        "edges. [Derivation and registered tests](../paper/experiments.md).",
        "The six target forces agree with an [independent nested integral](../tests/test_flat_pressure.py)",
        "within 0.00000001 N. This checks integration of a specified law.",
        "The law still needs material measurements.","",
        "| Width (mm) | Force (N) | Indent (mm) | Transverse contact width (mm) |",
        "|---:|---:|---:|---:|"]
    for r in rows[:24:4]:
        lines.append(f'| {r["span_mm"]} | {r["load_N"]:.2f} | {r["indent_mm"]:.4f} | {r["extent_mm"]:.3f} |')
    lines+=["","The thinnest band can fall between samples 5 mm apart.",
        "The two pitches are 10 and 5 mm. Each order is the number",
        "of subdivisions along each element edge. Shared nodes include",
        "corners. Centroids use one site per subtriangle. Each orbit",
        "uses three sites with a changing starting angle and exact",
        "second moments on the element. Counts per rectangular cell",
        "exclude the common outer edge for shared nodes.","",
        "## All rules at both pitches","",
        "| Rule | Order | Sites | Pass 10 mm /48 | Pass 5 mm /48 | Failed offsets /12,288 | Lost | Worst Z | Side | Center (mm) |",
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for r in summary:
        lines.append(f'| {NAMES[r["rule"]]} | {r["order"]} | {r["sites_per_cell"]} | {r["ten_mm_pass"]} | '
                     f'{r["five_mm_pass"]} | {r["failed"]} | {r["lost"]} | {r["vertical"]:.2%} | '
                     f'{r["lateral"]:.2%} | {r["center_mm"]:.3f} |')
    lines+=["",f'In total {all_pass}/1,632 envelopes pass all 128 offsets. Require',
        "vertical force within 5% of target, lateral reaction below",
        "or equal to 2% of target and centroid error ≤1 mm. A loss of",
        "support fails independently. An undefined center contributes",
        "no value to the center bound. Each envelope uses one width,",
        "load, mesh pitch, diagonal pattern, yaw and rule. The offsets",
        "cover two mesh pitches in both directions. Reported maxima",
        "are sampled extrema. No assumption of statistical independence.","",
        "## Next contact comparison","",
        "Only the shared order 12 and orbit order 6 cover the full set.",
        "The best rule under 24 sites per cell remains shared order four",
        "by worst normalized error. It misses the target. The denser",
        "check uses 10 mm order twelve and 5 mm order six to match the",
        "0.833 mm material spacing. Check actual pressure under motion,",
        "clock, shear history, loaded sites and crossings before interpreting",
        "a changed grip. This test fixes the undeformed sheet in place.",
        "It does not demonstrate lifting or wrinkle formation.","",
        "[1,632 envelopes](flatrule.csv) include the location and force at",
        "the worst normalized error. [Rule summary](flatrule_summary.csv)",
        "lists all worst IDs. Panel B uses cases 108, 300 and 588 from",
        "the stored sweep at zero longitudinal offset.","",
        "```sh",g[INPUTS][108]["replay"],g[INPUTS][588]["replay"],
        "python -m scripts.flat_report","```","",*sources(g),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(15_000_000):
        g=groups(INPUTS)
        detail,summary=results(g)
        style()
        plot(g)
        write_table(E/"flatrule.csv",detail)
        write_table(E/"flatrule_summary.csv",summary)
        (E/"flatrule.md").write_text(report(g))
