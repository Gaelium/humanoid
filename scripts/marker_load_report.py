"""F26d. Compare the gradient and the motion at common frame-zero states."""
import numpy as np

from robot.storage import Budget
from scripts import marker_force
from scripts.cloth_report import E,style,groups,save,plt,COLORS,write_table,sources
from scripts.drive_sample import high

INPUTS="markerload hanginit initfine"


def describe(r):
    c,m=r["initial"],r["metrics"]
    s=m["startup"]
    assert m["net_uN"]<=1. and m["net_uNm"]<=1. and m["free_markers"]==10
    assert abs(m["force_energy_mJ"]-s["final_mJ"])<=1.e-6
    z=m["groups"]
    assert z["driven"]["nodes"]==2 and z["released"]["nodes"]==10
    assert z["other"]["nodes"]==np.prod(c["mesh"])-12
    assert max(z[k]["first_m_s"] for k in ("released","other"))==m["free_speed"]
    for d in z.values():
        assert abs(d["first_m_s"]-c["dt"]*d["max_accel_m_s2"])<=1.e-6
        assert abs(d["mass_mg"]*d["max_accel_m_s2"]*1.e-6-d["force_N"])<=1.1e-6
    row=dict(id=r["id"],case=r["case"],nx=c["mesh"][0],ny=c["mesh"][1],
             setting=c["setting"],khz=round(.001/c["dt"]),events=" ".join(r["events"]),
             **{k:v for k,v in m.items() if k not in ("groups","startup","strain_nodes")},**s)
    row.update(edge0=m["strain_nodes"][0],edge1=m["strain_nodes"][1])
    for kind,item in z.items():
        row.update({kind+"_"+k:v for k,v in item.items()})
    return row


def results(g):
    rows=[]
    for r,c in zip(g["markerload"],marker_force.cases(),strict=True):
        assert r["initial"]==c
        prior=g[c["from_set"]][c["from_case"]]
        check=prior["metrics"]["startup"]
        assert r["assets_sha256"]==prior["assets_sha256"]
        assert all(v==check[k] for k,v in r["metrics"]["startup"].items())
        assert not r["events"] and abs(prior["metrics"]["initial_strain"]-r["metrics"]["strain"])<2.e-6
        row=describe(r)
        row.update(motion=prior["id"],early_m_s=check["early_m_s"],stop=check["speed_step"],
                   motion_flags=" ".join(prior["events"]),finer=None,half_m_s=None,
                   half_peak_m_s=None,half_stop=None,half_flags=None)
        if row["nx"]==33:
            extra=g["hanginit"][8+c["from_case"]]
            assert extra["initial"]==dict(prior["initial"],dt=c["dt"]/2)
            assert extra["assets_sha256"]==prior["assets_sha256"]
            status=extra["metrics"]["startup"]
            row.update(finer=extra["id"],half_m_s=row["free_speed"]*.5,
                       half_peak_m_s=status["early_m_s"],half_stop=status["speed_step"],
                       half_flags=" ".join(extra["events"]))
        rows.append(row)
    assert len(rows)==18
    assert all(r["limiting"]=="released" and r["on_released"]==1 for r in rows[1::2])
    assert all(r["limiting"]=="other" for r in rows[::2])
    return rows


def plot(g):
    z=results(g)
    fig,(a,b)=plt.subplots(1,2,figsize=(12.6,5.2),gridspec_kw=dict(width_ratios=(1.2,1.)))
    fig.subplots_adjust(left=.081,right=.98,bottom=.224,top=.767,wspace=.26)
    fig.text(.031,.923,"A released marker accelerates fastest in every fitted sheet",
             weight="bold",fontsize=15.7)
    fig.text(.031,.859,"Frame zero   /   public cotton training motion   /   estimates include gravity and strain, excluding contact and driver response",
             fontsize=9.6,color="#455d6b")
    x=np.arange(len(z)//2)
    for j,k in enumerate(("released","other")):
        for i in (0,1):
            y=[r[k+"_first_m_s"] for r in z[i::2]]
            a.scatter(x-.16+.32*i,y,s=25,c=COLORS[j],marker="o^"[i],zorder=3,
                      label=("Interpolated","Fitted")[i]+(" · marker"," · other")[j])
    a.set(xticks=x,xticklabels=[str(r["setting"]) for r in z[1::2]],ylim=(-.18,5.45),
          ylabel="Fastest first step (m/s)",xlabel="Material setting",xlim=(-.48,8.48))
    for x0 in (3.5,7.5):
        a.axvline(x0,ls=":",c="#435d6e",lw=.8)
    for j,label in enumerate(("17 × 25","33 × 49","65 × 97")):
        a.text((1.48,5.5,8.)[j],4.98,label,ha="center",fontsize=8.9)
    a.legend(loc="lower center",bbox_to_anchor=(.5,-.42),ncol=2,frameon=False,fontsize=8)
    b.axhline(10.,ls="--",lw=1.,c="#b44d29")
    for i in (0,1):
        for r in z[i::2]:
            def mark(x,y,color):
                b.scatter(x,y,s=48,c=color,marker="o^"[i],edgecolor="white",linewidth=.5,zorder=3)
            mark(r["free_speed"],r["early_m_s"],COLORS[0])
            if r["half_m_s"] is not None:
                b.plot([r["free_speed"],r["half_m_s"]],[r["early_m_s"],r["half_peak_m_s"]],
                       c="#81929c",lw=.7,zorder=1)
                mark(r["half_m_s"],r["half_peak_m_s"],COLORS[2])
    top=z[-1]
    b.annotate("Fine fit stops at step 2",(top["free_speed"],top["early_m_s"]),xytext=(2.97,17.3),
               fontsize=8.7,arrowprops=dict(arrowstyle="->",color="#415660"))
    b.set(xlim=(.97,4.82),ylim=(4.,24.),ylabel="Observed startup peak (m/s)",xlabel="Estimated first step (m/s)")
    b.text(.01,-.254,"Segments connect the same 33 × 49 shape at 48 kHz (green)\nand 96 kHz (purple). The dashed line marks the 10 m/s guard.",
           transform=b.transAxes,fontsize=8.3,va="top",color="#455d6b")
    a.set_title("A    Who has the highest acceleration?",loc="left",fontsize=11.)
    b.set_title("B    Small first steps can still lead to aborts",loc="left",fontsize=11.)
    save(fig,"marker_load")


def report(g):
    z=results(g)
    t=z[-1]
    stops=sum(r["stop"] is not None for r in z)
    half=sum(r["half_stop"] is not None for r in z)
    lines=["# F26d · release of a measured cloth shape","",
        "![Free marker acceleration](figures/marker_load.svg)","",
        "In nine of nine fitted shapes the limiting free node is",
        "one of the ten observations released at the first step.",
        "Each fitted shape also places one end of the most strained",
        "edge at such a marker. In all nine interpolations a different",
        "free node limits the first step. These are estimates at rest.","",
        "On the 65 × 97 fit the fastest released node has",
        f'{t["released_mass_mg"]:.3f} mg of cloth carrying {t["released_force_N"]:.3f} N,',
        f'with {t["released_max_accel_m_s2"]:,.0f} m/s² acceleration. A first',
        f'explicit step from rest gives {t["released_first_m_s"]:.3f} m/s there and at most',
        f'{t["other_first_m_s"]:.3f} m/s elsewhere on the free cloth. The dynamic run',
        f'reaches {t["early_m_s"]:.3f} m/s on zero-based step {t["stop"]}. The newly freed',
        "locations were excluded from the original optimizer residual.",
        "They are included in every dynamic test.","",
        "## Force and motion at identical starting geometry","",
        "Each [prior motion](startup.md) has an identical frame-zero asset",
        "hash and all common checks match. Compare the bilinear start",
        "followed by the fit. Nodal estimates use the same mass fractions",
        "and initial elastic energy plus gravity. The two driven locations",
        "stay constrained. Their reactions are reported separately. Net",
        "elastic force and moment are below 1 µN and 1 µN m. Dynamic",
        "peaks include all proposals in the first 50 ms through a stop.",
        "The final column counts from step zero.","",
        "| Grid | Setting | Marker (m/s) | Other (m/s) | Peak strain (%) | Simulated peak (m/s) | Stop step |",
        "|---|---:|---:|---:|---:|---:|---:|"]
    for left,right in zip(z[::2],z[1::2],strict=True):
        pair=[left,right]
        def show(k):
            return " / ".join(f'{r[k]*(100 if k=="strain" else 1):.3f}' for r in pair)
        step=" / ".join(str(r["stop"]) if r["stop"] is not None else "—" for r in pair)
        lines.append(f'| {left["nx"]} × {left["ny"]} | {left["setting"]} | {show("released_first_m_s")} | '+
                     f'{show("other_first_m_s")} | {show("strain")} | {show("early_m_s")} | {step} |')
    lines+=["","## What a smaller step changes","",
        f'All 18 first-step estimates are under 10 m/s. {stops}/18 dynamic',
        f'comparisons stop. On the middle grid another {half}/8 stop at',
        "twice the integration rate. Halving the timestep halves the",
        "estimated kick. For the setting 3 fit the first step falls",
        f'from {z[9]["free_speed"]:.3f} to {z[9]["half_m_s"]:.3f} m/s. The peak changes from',
        f'{z[9]["early_m_s"]:.3f} to {z[9]["half_peak_m_s"]:.3f} m/s. No step here establishes',
        "convergence, actual material accuracy or causality of later stops.",
        "The fit used 1,500 iterations. Its residual on the unconstrained",
        "nodes does not bound the ten release reactions. Test distributed",
        "and uncertain observations before changing material parameters.","",
        "[18 diagnostics](marker_load.csv) include IDs for 26 earlier motions,",
        "three node groups, masses, first-step estimates and strain locations.",
        "Source is the same [cotton training prefix and license](cotton.md).",
        "Coordinates remain local. Run `python -m scripts.marker_load_report`.","",
        *sources({"markerload":g["markerload"]}),""]
    return "\n".join(lines)


if __name__=="__main__":
    with Budget().reserve(14_000_000):
        g=groups(INPUTS)
        write_table(E/"marker_load.csv",results(g))
        style()
        plot(g)
        (E/"marker_load.md").write_text(report(g))
